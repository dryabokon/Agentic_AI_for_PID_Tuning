"""The operator console: one catalog of commands for the drone, taken from a button, a terminal or an agent alike.

    a button / a typed or spoken line (the agent) / curl   ->   Console.command()   ->   the rules   ->   the mission loop

Everything a caller may ask for is an entry of COMMANDS; what is refused is decided here, in code, with the reason and,
where there is one, the allowed value (`instead`). A command is only accepted by the caller's thread: it is flown by the
experiment's own thread (Console.run / Console.pump), which calls the methods the experiment already has (MissionManager,
the planners). Nothing here computes a flight.

    flight commands   one at a time. A new one replaces what is flown (the running loop is interrupted) unless it is
                      sent with then=true: then it waits for its turn.
    now commands      done at the next frame, whatever is flown (a speed, the camera, the target, hold).
    hold              STOP: empties the queue and interrupts what is flown; needs no model and no confirmation.

Standard library only, so the rules are tested without the simulator (src/tests/test_console.py).
"""
import json
import math
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG = Path(__file__).resolve().parent / "configs" / "console.json"
PAGE = Path(__file__).resolve().parent / "templates" / "console.html"
AUTHORS = ("operator", "agent", "cli", "system")
CIRCUITS = ("square", "rect", "triangle", "star", "hexagon", "eight", "clover", "back_forth", "up_down")
TARGET_CIRCUITS = ("clover", "eight")
RECENT_S, RECENT_MAX = 60.0, 20

# name -> (title, kind, {parameter: (kind, required, help)})
# kind of a command: flight (one at a time) / now (at the next frame); of a parameter: number / integer / circuit /
# target_circuit
COMMANDS = {
    "takeoff": ("Take off and hold", "flight", {}),
    "follow": ("Follow the target by the camera at the follow distance, until it has been held there or is lost",
               "flight", {}),
    "run_laps": ("Follow the target for several laps: before each lap the target is put ahead of the drone", "flight", {
        "laps": ("integer", True, "how many laps")}),
    "fly_circuit": ("Fly a figure from where the drone is", "flight", {
        "name": ("circuit", True, "the figure"),
        "radius": ("number", False, "its size, metres (default: defaults.circuit_radius_m)"),
        "laps": ("integer", False, "how many times (default 1)")}),
    "return_home": ("Fly back over the start point and hold there", "flight", {}),
    "land": ("Land here", "flight", {}),
    "end_session": ("Land and end the session: the run's report is written", "flight", {}),
    "hold": ("Stop what is flown, empty the queue and hold", "now", {}),
    "set_speed": ("Set the drone's top speed", "now", {"speed": ("number", True, "metres per second")}),
    "set_target_speed": ("Set the target's speed", "now", {"speed": ("number", True, "metres per second")}),
    "reset_target": ("Put the target back at its start", "now", {
        "circuit": ("target_circuit", False, "the path it then flies (default: the one it has)")}),
    "camera_pitch": ("Tilt the camera", "now", {"pitch": ("number", True, "degrees: minus looks at the ground, plus at "
                                                                             "the sky")}),
}
THEN = ("bool", False, "true: start when what is flown now is finished, instead of replacing it (steps in a row)")
NEEDS_AIR = ("follow", "run_laps", "fly_circuit")       # these take off by themselves when the drone is on the ground
READS = {"read_state": "Read the state: the drone, the target, what is flown and what waits, limits, the last "
                       "minute's events"}
DOING = {"takeoff": "taking off", "follow": "following the target", "run_laps": "following the target, by laps",
         "fly_circuit": "flying a figure", "return_home": "returning home", "land": "landing",
         "end_session": "landing to end the session"}


def catalog():
    """The commands and the reads as data: what the page draws and the agent is given as tools."""
    out = []
    for name, (title, kind, params) in COMMANDS.items():
        params = dict(params, then=THEN) if kind == "flight" else params
        out.append({"name": name, "title": title, "kind": kind,
                    "params": [{"name": p, "kind": k, "required": r, "help": h} for p, (k, r, h) in params.items()]})
    return out + [{"name": name, "title": title, "kind": "read", "params": []} for name, title in READS.items()]


def load_config(path=CONFIG):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def env_value(name, root=ROOT):
    """A secret from the environment or the repo's .env, or None."""
    import os
    if os.environ.get(name):
        return os.environ[name]
    path = Path(root) / ".env"
    if path.is_file():
        for line in path.read_text(encoding="utf-8").splitlines():
            key, _, value = line.partition("=")
            if key.strip() == name:
                return value.strip().strip('"').strip("'") or None
    return None


class Refused(Exception):
    """A rule said no: why, and the parameters that would be allowed, if there are such."""

    def __init__(self, reason, instead=None):
        super().__init__(reason)
        self.reason, self.instead = reason, instead


class Console:
    def __init__(self, parent, cfg=None, clock=time.time):
        self.parent = parent                  # the Experimentor: its planners and managers fly the commands
        self.cfg = cfg or load_config()
        self.limits, self.clock = self.cfg["limits"], clock
        self.lock = threading.RLock()
        self.t0 = clock()
        self.live = False                     # True while Console.run() leads the flight (the --mission console run)
        self.airborne = False
        self.records, self.journal = [], []
        self.queue, self.now, self.current = [], [], None      # flights waiting, now commands waiting, the flight flown
        self.why_interrupted = None           # stopped / replaced: what the interrupted flight's record will say
        self.track = []                       # (seconds, position) of the last second: the speed is read off it
        self.on_stop = None                   # called when hold is accepted (the agent drops its unsent commands)

    # ------------------------------------------------------------------------------------------------ the journal
    def seconds(self):
        return round(self.clock() - self.t0, 1)

    def note(self, who, kind, text, **more):
        with self.lock:
            entry = dict({"n": len(self.journal), "t": self.seconds(), "who": who, "kind": kind, "text": text}, **more)
            self.journal.append(entry)
            folder = getattr(self.parent, "folder_output_current_experiment", None)
            if folder:
                try:
                    with open(str(folder) + "console_journal.jsonl", "a", encoding="utf-8") as f:
                        f.write(json.dumps(entry, ensure_ascii=False) + "\n")
                except OSError:
                    pass                      # the journal on disk is a record, never a reason to stop a flight
            return entry

    def say(self, who, text, kind="chat"):
        return self.note(who, kind, text)

    # ------------------------------------------------------------------------------------------------ the rules
    def _number(self, params, key, kind):
        value = params[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise Refused(f"{key} must be a number")
        if kind == "integer" and int(value) != value:
            raise Refused(f"{key} must be a whole number")
        return int(value) if kind == "integer" else float(value)

    def _within(self, params, key, low, high, unit):
        if not low <= params[key] <= high:
            allowed = min(max(params[key], low), high)
            raise Refused(f"{key} {params[key]:g} {unit} is outside {low:g} to {high:g} {unit}",
                          instead=dict(params, **{key: allowed}))

    def _verdict(self, name, params):
        """The checked parameters of a command, or Refused. Nothing changes."""
        if name not in COMMANDS:
            raise Refused(f"there is no command {name}: the catalog has {', '.join(COMMANDS)}")
        title, kind, spec = COMMANDS[name]
        spec = dict(spec, then=THEN) if kind == "flight" else spec
        if not isinstance(params, dict):
            raise Refused("params must be an object")
        unknown = [key for key in params if key not in spec]
        if unknown:
            raise Refused(f"{name} takes no {', '.join(unknown)}" + (f": it takes {', '.join(spec)}" if spec else ""))
        out = {}
        for key, (ptype, required, _) in spec.items():
            if params.get(key) is None:
                if required:
                    raise Refused(f"{name} needs {key}")
                continue
            if ptype in ("number", "integer"):
                out[key] = self._number(params, key, ptype)
            elif ptype == "bool":
                if not isinstance(params[key], bool):
                    raise Refused(f"{key} must be true or false")
                out[key] = params[key]
            else:
                allowed = CIRCUITS if ptype == "circuit" else TARGET_CIRCUITS
                if params[key] not in allowed:
                    raise Refused(f"{key} is one of {', '.join(allowed)}")
                out[key] = params[key]
        lim = self.limits
        if name == "fly_circuit":
            out.setdefault("radius", self.cfg["defaults"]["circuit_radius_m"])
            out.setdefault("laps", self.cfg["defaults"]["circuit_laps"])
            self._within(out, "radius", lim["radius_min_m"], lim["radius_max_m"], "m")
        if name in ("fly_circuit", "run_laps"):
            self._within(out, "laps", 1, lim["laps_max"], "laps")
        if name in ("set_speed", "set_target_speed"):
            self._within(out, "speed", lim["speed_min"], lim["speed_max"], "m/s")
        if name == "camera_pitch":
            self._within(out, "pitch", lim["camera_pitch_min_deg"], lim["camera_pitch_max_deg"], "deg")
        if name in ("set_target_speed", "reset_target") and getattr(self.parent, "Controller_Target", None) is None:
            raise Refused("this run has no simulated target to command")
        if kind == "flight":
            if not self.live:
                raise Refused("this run flies its own fixed mission: start it with --mission console to command flights "
                              "(hold, the speeds, the camera and the target work in any run)")
            if getattr(self.parent, "should_be_closed", False):
                raise Refused("the session is ending")
            after = self._after(out.get("then"))
            if name == "takeoff" and after["airborne"]:
                raise Refused("the drone is already in the air" if self.airborne else "a takeoff is already ordered")
            if name in ("land", "return_home") and not after["airborne"]:
                raise Refused("the drone is on the ground", instead=None)
            if after["ending"] and out.get("then"):
                raise Refused("the session ends before this would start")
            if out.get("then") and len(self.queue) >= lim["queue_max"]:
                raise Refused(f"at most {lim['queue_max']} flights wait in a row")
        return out

    def _after(self, then):
        """Where the drone will be when a new flight starts: after what waits (then) or after what it replaces."""
        before = [r["name"] for r in ([self.current] if self.current else []) + self.queue] if then else \
                 [self.current["name"]] if self.current and self.current["name"] in ("takeoff", "land", "end_session") else []
        airborne, ending = self.airborne, False
        for name in before:
            if name in ("takeoff",) + NEEDS_AIR:
                airborne = True
            if name in ("land", "end_session"):
                airborne = False
            ending = ending or name == "end_session"
        return {"airborne": airborne, "ending": ending}

    def check(self, name, params):
        """What a command would do; nothing changes."""
        with self.lock:
            try:
                return {"ok": True, "params": self._verdict(name, params or {}), "text": self._words(name, params or {})}
            except Refused as refusal:
                return {"ok": False, "text": refusal.reason, "instead": refusal.instead}

    @staticmethod
    def _words(name, params):
        inner = ", ".join(f"{k}={v:g}" if isinstance(v, float) else f"{k}={v}" for k, v in params.items() if k != "then")
        return f"{name}({inner})" + (" after what is flown" if params.get("then") else "")

    # ------------------------------------------------------------------------------------------------ taking a command
    def command(self, name, params=None, author="operator"):
        """Check, then accept: the record of the command (refused: with the reason). Any thread may call it."""
        params = params or {}
        if author not in AUTHORS:
            author = "cli"
        with self.lock:
            record = {"id": len(self.records), "t": self.seconds(), "name": name, "params": params, "author": author,
                      "state": "waiting", "text": self._words(name, params if isinstance(params, dict) else {}),
                      "instead": None, "result": None}
            self.records.append(record)
            try:
                record["params"] = params = self._verdict(name, params)
            except Refused as refusal:
                record.update(state="refused", text=refusal.reason, instead=refusal.instead)
                self.note(author, "refused", f"{name}: {refusal.reason}", command=record["id"])
                return dict(record)
            record["text"] = self._words(name, params)
            if name == "hold":
                self._drop_queue("stopped")
                landing = self.current and self.current["name"] in ("takeoff", "land", "end_session")
                if self.current and not landing:
                    self._interrupt("stopped")
                self.now.append(record)
                self.note(author, "command", "Hold: the queue is emptied" +
                          (f"; the {DOING[self.current['name']]} goes on, it is not interrupted" if landing else ""),
                          command=record["id"])
                if self.on_stop and author != "agent":
                    self.on_stop("STOP was pressed")
            elif COMMANDS[name][1] == "now":
                self.now.append(record)
                self.note(author, "command", record["text"], command=record["id"])
            else:
                if not params.get("then"):
                    self._drop_queue("replaced")
                    if self.current and self.current["name"] not in ("takeoff", "land", "end_session"):
                        self._interrupt("replaced")
                self.queue.append(record)
                self.note(author, "command", record["text"], command=record["id"])
            return dict(record)

    def _drop_queue(self, state):
        for record in self.queue:
            record["state"] = state
        self.queue = []

    def _interrupt(self, why):
        self.why_interrupted = why
        self.parent.interrupt = True          # the flight's own loop sees it at its next frame and returns

    # ------------------------------------------------------------------------------------------------ the mission thread
    def pump(self):
        """Every frame, by the experiment's thread (Experimentor.process_key): the now commands, and the track."""
        position = getattr(self.parent, "position", None)
        if position is not None:
            now = self.clock()
            self.track = [(t, p) for t, p in self.track if now - t <= 1.0] + [(now, [float(v) for v in position[:3]])]
        while True:
            with self.lock:
                if not self.now:
                    return
                record = self.now.pop(0)
                record["state"] = "running"
            self._finish(record, lambda: getattr(self, "_do_" + record["name"])(record["params"]))

    def step(self):
        """Between flights, by the experiment's thread: the next flight of the queue, flown to its end."""
        self.pump()
        with self.lock:
            if not self.queue:
                return False
            record = self.current = self.queue.pop(0)
            record["state"] = "running"
            self.why_interrupted, self.parent.interrupt = None, False
        self.note("system", "flight", f"Started: {record['text']}", command=record["id"])
        self._finish(record, lambda: getattr(self, "_do_" + record["name"])(record["params"]))
        with self.lock:
            self.current, self.parent.interrupt = None, False
        if record["name"] not in ("land", "end_session") and self.airborne:
            self._settle()
        return True

    def _finish(self, record, run):
        try:
            result = run()
            with self.lock:
                flight = COMMANDS[record["name"]][1] == "flight"
                record["state"] = self.why_interrupted if flight and self.why_interrupted else "done"
                record["result"] = result
        except Exception as error:            # a flight that failed is said, the console goes on
            with self.lock:
                record["state"], record["result"] = "failed", f"{type(error).__name__}: {error}"
        if COMMANDS[record["name"]][1] == "flight" or record["state"] == "failed":
            self.note("system", "result", f"{record['text']}: {record['state']}" +
                      (f" ({record['result']})" if record["result"] else ""), command=record["id"], state=record["state"])

    def run(self):
        """The --mission console run: the drone waits for commands, on the ground or holding, until the session is ended."""
        P = self.parent
        self.live = P.console_mode = True
        self.note("system", "session", "The console leads this flight: the drone waits for commands")
        while not P.should_be_closed:
            time.sleep(0.01)
            P.HB.do_heartbeat()
            P.MissionManager.grab_and_process()
            P.process_key(P.UI.get_key() if P.UI is not None else None)
            self.step()
        self.note("system", "session", "The session is ended")

    # ------------------------------------------------------------------------------------------------ flying a command
    def _settle(self):
        """After a flight: nothing is left in the drone's queue and no mission is active, so it holds."""
        P = self.parent
        P.do_follow_me = False
        P.MissionManager.stop_all()
        P.PathPlanner.stop()
        P.MissionPlanner2D.deactivate()
        P.MissionPlanner2D.update_config(P.config)
        P.Controller.update_config(P.config)

    def _need_air(self):
        if not self.airborne:
            self._do_takeoff({})

    def _do_takeoff(self, params):
        self.parent.MissionManager.ensure_mission_ready()
        self.airborne = True

    def _followed(self):
        planner = self.parent.MissionPlanner2D
        if planner.party:
            return "the target was held at the follow distance"
        if getattr(planner, "too_close", False):
            return "the drone came nearer than the minimum distance"
        return "the target is lost" if planner.mission_failed else None

    def _do_follow(self, params):
        self._need_air()
        P = self.parent
        P.MissionPlanner2D.start_lap()
        P.ROIs, P.MissionManager.last_image = [], None
        P.MissionManager.fly_laps(0)
        return self._followed()

    def _do_run_laps(self, params):
        self._need_air()
        self.parent.MissionManager.fly_laps(params["laps"], final_lap=False)
        return self._followed()

    def _do_fly_circuit(self, params):
        self._need_air()
        P, M = self.parent, self.parent.MissionManager
        P.PathPlanner.stop()
        points = M.set_mission_by_name(params["name"], R=params["radius"], n_laps=params["laps"],
                                       dynamic_orientation=True, orientation_bias_deg=0)
        waited = self.clock()                 # the flight controller takes the points a moment later
        while not P.interrupt and self.clock() - waited < 5.0 and \
                not P.Controller.get_mission_state().get("queue_positions", 0):
            time.sleep(0.01)
            P.HB.do_heartbeat()
            M.grab_and_process()
        M.cycle_fly_circuit()
        return f"{points} points"

    def _do_return_home(self, params):
        self.parent.MissionManager.stop_all()
        self.parent.MissionManager.fly_home()

    def _do_land(self, params):
        self.parent.MissionManager.fly_land()
        self.airborne = False

    def _do_end_session(self, params):
        if self.airborne:
            self._do_land({})
        self.parent.should_be_closed = True

    def _do_hold(self, params):
        if self.current:                      # a flight being flown is settled by step() when its loop returns
            return
        if self.airborne or not self.live:    # a fixed run keeps no account of the air: its Stop is the page's old one
            self._settle()

    def _do_set_speed(self, params):
        P = self.parent
        P.config.v_max = params["speed"]
        P.MissionPlanner2D.update_config(P.config)
        P.Controller.update_config(P.config)

    def _do_set_target_speed(self, params):
        controller = self.parent.Controller_Target
        controller.PID.config.v_max = params["speed"]
        controller.update_config(controller.PID.config)

    def _do_reset_target(self, params):
        if params.get("circuit"):
            self.parent.config.circuit_target = params["circuit"]
        self.parent.reset_target()

    def _do_camera_pitch(self, params):
        P = self.parent
        P.config.cam_pitch_deg = int(round(params["pitch"]))
        P.Grabber_SITL.cam_pitch_deg = P.config.cam_pitch_deg

    # ------------------------------------------------------------------------------------------------ reading
    def _speed(self):
        if len(self.track) < 2:
            return None
        (t0, p0), (t1, p1) = self.track[0], self.track[-1]
        return round(math.dist(p0, p1) / (t1 - t0), 1) if t1 - t0 > 0.2 else None

    def read_state(self):
        """The world for the page, the agent and a terminal alike: one answer, nothing left for the reader to compute.
        x is east and y is north of the start point, metres; headings and bearings are deg clockwise from north."""
        P = self.parent
        with self.lock:
            position, target = getattr(P, "position", None), getattr(P, "target_current", None)
            yaws, config = getattr(P, "yaws", None), P.config
            planner = getattr(P, "MissionPlanner2D", None)
            drone = None
            if position is not None:
                heading = round((90.0 - math.degrees(yaws[-1])) % 360) if yaws else None
                drone = {"x": round(float(position[0]), 1), "y": round(float(position[1]), 1),
                         "height": round(float(position[2]), 1), "heading": heading, "speed": self._speed(),
                         "speed_max": round(float(config.v_max), 1),
                         "metres_to_home": round(math.hypot(position[0], position[1]), 1)}
            seen = None
            if target is not None:
                controller = getattr(P, "Controller_Target", None)
                seen = {"x": round(float(target[0]), 1), "y": round(float(target[1]), 1),
                        "height": round(float(target[2]), 1),
                        "speed": round(float(controller.PID.config.v_max), 1) if controller is not None else None,
                        "circuit": getattr(config, "circuit_target", None),
                        "in_camera_view": getattr(P, "ROI", None) is not None}
                if position is not None:
                    east, north = target[0] - position[0], target[1] - position[1]
                    seen.update(metres=round(math.dist([float(v) for v in target[:3]], [float(v) for v in position[:3]]), 1),
                                bearing=round(math.degrees(math.atan2(east, north)) % 360))
            now = self.seconds()
            events = [{k: j[k] for k in ("t", "who", "kind", "text")} for j in self.journal
                      if j["kind"] not in ("chat", "plan") and j["t"] >= now - RECENT_S]
            brief = lambda r: r and {"id": r["id"], "command": r["text"], "author": r["author"]}
            return {"schema_version": 1, "seconds": now,
                    "run": "console" if self.live else "a fixed mission (flights are not commanded)",
                    "ending": bool(getattr(P, "should_be_closed", False)),
                    "doing": DOING[self.current["name"]] if self.current else
                             ("holding" if self.airborne else "on the ground") if self.live else "flying its mission",
                    "airborne": self.airborne if self.live else None,
                    "drone": drone, "target": seen,
                    "follow": planner and {"mode": planner.mode, "lap": getattr(planner.PID, "current_lap_id", None),
                                           "distance_m": getattr(config, "follow_distance_m", None),
                                           "min_distance_m": getattr(config, "follow_min_distance_m", None),
                                           "held": bool(planner.party),
                                           "too_close": bool(getattr(planner, "too_close", False)),
                                           "lost": bool(planner.mission_failed) and
                                                   not getattr(planner, "too_close", False)},
                    "camera": {"pitch": config.cam_pitch_deg, "fov": config.fov_deg},
                    "flying": brief(self.current), "waiting": [brief(r) for r in self.queue],
                    "limits": self.limits, "circuits": list(CIRCUITS), "target_circuits": list(TARGET_CIRCUITS),
                    "last_minute": events[-RECENT_MAX:]}

    def view(self, since=0):
        """What the page polls: the state and the journal's new lines."""
        with self.lock:
            return {"state": self.read_state(), "journal": self.journal[max(0, int(since)):],
                    "journal_size": len(self.journal)}

    def setup(self):
        """What does not change during a run."""
        return {"catalog": catalog(), "limits": self.limits, "defaults": self.cfg["defaults"],
                "anchor": self.cfg["anchor"], "circuits": list(CIRCUITS), "target_circuits": list(TARGET_CIRCUITS)}


def install(app, console, agent=None):
    """The console's routes on the experiment's Flask app: the page and /api/console/... . Call it before the server
    starts. A POST is JSON only, so a form of another site cannot send a command."""
    from flask import jsonify, request

    def local():
        return request.remote_addr in ("127.0.0.1", "::1")

    @app.route("/console")
    def console_page():
        html = PAGE.read_text(encoding="utf-8")
        token = env_value("CESIUM_ION_TOKEN") if local() else None      # the token is given to this machine only
        return html.replace("__TOKEN__", json.dumps(token)), 200, {"Content-Type": "text/html; charset=utf-8",
                                                                    "Cache-Control": "no-store"}

    @app.route("/api/console")
    def console_view():
        view = console.view(request.args.get("since", 0, type=int))
        view["agent"] = agent.view() if agent is not None else {"status": "off", "why": "no agent in this run"}
        return jsonify(view)

    @app.route("/api/console/setup")
    def console_setup():
        return jsonify(console.setup())

    @app.route("/api/console/read")
    def console_read():                       # word for word what the agent is given
        return jsonify(console.read_state())

    @app.route("/api/console/check", methods=["POST"])
    def console_check():
        body = request.get_json()
        return jsonify(console.check(body.get("name"), body.get("params")))

    @app.route("/api/console/command", methods=["POST"])
    def console_command():
        body = request.get_json()
        author = body.get("author") if body.get("author") in ("operator", "cli") else "cli"
        return jsonify(console.command(body.get("name"), body.get("params"), author))

    @app.route("/api/console/chat", methods=["POST"])
    def console_chat():
        if agent is None:
            return jsonify({"ok": False, "text": "no agent in this run"}), 409
        try:
            agent.say(request.get_json().get("text"))
        except Refused as refusal:
            return jsonify({"ok": False, "text": refusal.reason}), 409
        return jsonify({"ok": True})
