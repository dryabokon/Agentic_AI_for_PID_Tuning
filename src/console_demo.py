"""The operator console's page without Docker, PX4 or OpenGL: a point-mass drone and target (tests/fake_experiment.py)
behind the real console, agent and page. For trying the page, the voice and the dialogue; it proves no flight.

    cd src && python console_demo.py            # then http://localhost:8509/console
"""
import os
import sys
import threading

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "tests"))

from flask import Flask

import utils_console
import utils_console_agent
from fake_experiment import FakeExperiment

if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8509
    experiment = FakeExperiment(realtime=True)
    console = experiment.Console = utils_console.Console(experiment)
    agent = utils_console_agent.Agent(console)
    app = Flask(__name__)
    utils_console.install(app, console, agent)
    threading.Thread(target=console.run, daemon=True).start()
    print(f"console (simulated flight): http://localhost:{port}/console")
    app.run(host="127.0.0.1", port=port, debug=False, threaded=True)
