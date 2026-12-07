"""The operator console's own server: the page, and a session started from it on a chosen engine.

    cd src && python console_demo.py            # then http://localhost:8509/console
    cd src && python console_demo.py 8519 8520  # a second console beside it: its page's port, its sessions' port

    engine          what flies                                                  needs
    point masses    a point-mass drone and target (tests/fake_experiment.py)    nothing: it proves the rules and the
                                                                                dialogue, no flight
    native          the experiment itself (main_experiment.py) on its own       OpenGL
                    kinematic controller: the scene, the camera, the PID
    PX4             the experiment on PX4 SITL in Docker                        Docker and the image sitlserver
                                                                                (infrastructure/s1_build_XITL.sh)

A session on the experiment is a process of its own (main_experiment.py --mission console) with its page on another
port; this server passes the page's requests on to it, so the page's address stays one. A PX4 session starts the
container first, under this server's own name: a container of run_experiment.sh is never touched. The run is written
to shared_runs/ as any experiment's.
"""
import atexit
import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

SRC = Path(__file__).resolve().parent
ROOT = SRC.parent
sys.path.insert(0, str(SRC / "tests"))

import requests
from flask import Flask, Response, jsonify, request

import utils_console
import utils_console_agent
from fake_experiment import FakeExperiment

ENGINES = ("point masses", "native", "PX4")
SESSION_PORT = 8510                      # the page of a session on the experiment
PX4_PORT = 5000                          # the wrapper of PX4 in the container (config_air.connection_flight_controller)
CONTAINER, IMAGE = "sitl_console", "sitlserver"
START_S, PX4_START_S = 90.0, 120.0       # an experiment, a container must answer within this
LOG = Path(tempfile.gettempdir()) / "console_session.log"      # what the session's process printed


class Now:
    """Stands for the session's console (or agent) of this moment: the routes keep one object, a new session swaps
    what is behind it."""
    def __init__(self):
        self.it = None

    def __getattr__(self, name):
        return getattr(self.it, name)


class Sessions:
    """One session at a time. start(engine) ends the one before and begins another."""
    def __init__(self):
        self.console, self.agent = Now(), Now()
        self.engine, self.process, self.container = None, None, False
        self.lock = threading.Lock()
        self.http = requests.Session()

    # ------------------------------------------------------------------------------------------------ ending
    def end(self):
        if self.console.it is not None:           # a point-mass session: its flight is cut and its loop ends
            self.console.it.parent.interrupt = self.console.it.parent.should_be_closed = True
            self.console.it = self.agent.it = None
        if self.process is not None:
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(10)
                except subprocess.TimeoutExpired:
                    self.process.kill()
            self.process = None
        if self.container:
            docker("rm", "-f", CONTAINER)
            self.container = False

    # ------------------------------------------------------------------------------------------------ starting
    def start(self, engine):
        """None when the session is started, or why it is not: then a point-mass session is there instead."""
        if engine not in ENGINES:
            return f"no engine {engine!r}: there are {', '.join(ENGINES)}"
        with self.lock:
            self.end()
            why = None
            try:
                if engine == "PX4":
                    self._px4()
                if engine != "point masses":
                    self._experiment([] if engine == "PX4" else ["--connection_flight_controller", "none"])
            except RuntimeError as error:
                why = str(error)
                self.end()
                engine = "point masses"
            if engine == "point masses":
                experiment = FakeExperiment(realtime=True)
                self.console.it = experiment.Console = utils_console.Console(experiment, places_file=utils_console.PLACES)
                self.agent.it = utils_console_agent.Agent(self.console.it, prompt_path=utils_console_agent.PROMPT,
                                                          tools=utils_console_agent.TOOLS)
                threading.Thread(target=self.console.it.run, daemon=True).start()
            self.engine = engine
            return why

    def _px4(self):
        """PX4 SITL with its wrapper, as run_experiment.sh starts it, in this server's own container."""
        if answers(PX4_PORT):
            raise RuntimeError(f"port {PX4_PORT} is taken: another PX4 container is running (run_experiment.sh?). "
                               f"Stop it first")
        if docker("image", "inspect", IMAGE).returncode != 0:
            raise RuntimeError(f"Docker has no image {IMAGE}: build it with infrastructure/s1_build_XITL.sh "
                               f"(or Docker is not running)")
        docker("rm", "-f", CONTAINER)
        volumes = [f"--volume={ROOT / name}:/home/rosuser/{name}" for name in ("shared_runs", "src", "tools", "infrastructure")]
        made = docker("run", "-dt", "--name", CONTAINER, "-p", f"{PX4_PORT}:{PX4_PORT}", *volumes, "--workdir", "/home/rosuser",
                      IMAGE, "bash", "-c", "/home/rosuser/infrastructure/start_tmux_quad.sh --mission console")
        if made.returncode != 0:
            raise RuntimeError("the PX4 container did not start: " + (made.stderr or made.stdout).strip()[-300:])
        self.container = True
        wait(lambda: answers(PX4_PORT), PX4_START_S, "PX4's wrapper does not answer")
        time.sleep(15.0)                          # PX4 finds its position and heading: it does not arm before

    def _experiment(self, more):
        """The experiment as a process of its own, its page on SESSION_PORT."""
        log = open(LOG, "w", encoding="utf-8", errors="replace")
        self.process = subprocess.Popen([sys.executable, "main_experiment.py", "--mission", "console", "--ui_port", str(SESSION_PORT), *more],
                                        cwd=SRC, stdout=log, stderr=subprocess.STDOUT, env=dict(os.environ, PYTHONIOENCODING="utf-8"))

        def up():
            if self.process.poll() is not None:
                raise RuntimeError("the experiment ended at its start: " + tail(LOG))
            try:
                return self.http.get(f"http://127.0.0.1:{SESSION_PORT}/api/console/read", timeout=2).ok
            except requests.RequestException:
                return False
        wait(up, START_S, "the experiment does not answer: " + tail(LOG))

    # ------------------------------------------------------------------------------------------------ the page's requests
    def passed_on(self):
        """A request of the page for the session on the experiment, answered by it; None: this server answers."""
        path = request.path
        if self.process is None or path == "/api/console/new_session" or not (path.startswith("/api/console") or path == "/video_feed"):
            return None
        if self.process.poll() is not None:
            return jsonify({"text": "the session is ended: start a new one"}), 503
        url = f"http://127.0.0.1:{SESSION_PORT}{request.full_path}"
        try:
            if path == "/video_feed":
                feed = requests.get(url, stream=True, timeout=5)
                return Response(feed.iter_content(8192), content_type=feed.headers.get("Content-Type"))
            got = self.http.request(request.method, url, data=request.get_data(), timeout=120,
                                    headers={"Content-Type": request.content_type or "application/json"})
        except requests.RequestException:
            return jsonify({"text": "the session does not answer"}), 503
        return Response(got.content, got.status_code, content_type=got.headers.get("Content-Type"))


def docker(*words):
    try:
        return subprocess.run(["docker", *words], capture_output=True, text=True, timeout=120)
    except (OSError, subprocess.TimeoutExpired) as error:
        return subprocess.CompletedProcess(words, 1, "", f"docker: {error}")


def answers(port):
    try:
        socket.create_connection(("127.0.0.1", port), timeout=1).close()
        return True
    except OSError:
        return False


def wait(ready, seconds, why):
    until = time.time() + seconds
    while not ready():
        if time.time() > until:
            raise RuntimeError(why)
        time.sleep(1.0)


def tail(path, lines=4):
    try:
        return " | ".join(path.read_text(encoding="utf-8", errors="replace").strip().splitlines()[-lines:])[-400:]
    except OSError:
        return ""


if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8509
    if len(sys.argv) > 2:                     # a second console on this machine: its sessions on a port of their own
        SESSION_PORT = int(sys.argv[2])
    sessions = Sessions()
    sessions.start("point masses")
    atexit.register(sessions.end)
    app = Flask(__name__)
    utils_console.install(app, sessions.console, sessions.agent)
    app.before_request(sessions.passed_on)

    @app.after_request
    def setup_more(response):                 # what a session may be started on, and what this one is on
        if request.path == "/api/console/setup" and response.status_code == 200:
            setup = json.loads(response.get_data())
            setup.update(engines=list(ENGINES), engine=sessions.engine, new_session=True)
            response.set_data(json.dumps(setup))
        return response

    @app.route("/api/console/new_session", methods=["POST"])
    def console_new_session():
        if not request.is_json or request.remote_addr not in ("127.0.0.1", "::1"):
            return jsonify({"ok": False}), 403
        why = sessions.start((request.get_json() or {}).get("engine") or sessions.engine)
        return jsonify({"ok": why is None, "text": why, "engine": sessions.engine})

    print(f"console: http://localhost:{port}/console   (engines: {', '.join(ENGINES)})")
    app.run(host="127.0.0.1", port=port, debug=False, threaded=True)
