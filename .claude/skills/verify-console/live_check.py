"""Live check of the console's agent: each argument is said to it as an operator's line, and what came of it is printed
from the Mission cards (the calls of the catalog, a plan's steps, the refusals, the agent's words).

    python .claude/skills/verify-console/live_check.py "speed 50" "fly to A, then home and land" "stop"

It talks to a running console (cd src && python console_demo.py) and calls the paid model once or twice a line.
"""
import json
import sys
import time
import urllib.error
import urllib.request

BASE = "http://127.0.0.1:8509/api/console"


def call(path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(BASE + path, data=data, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=60) as f:
            return json.load(f)
    except urllib.error.HTTPError as e:
        return json.load(e)


def say(line, wait=120):
    for _ in range(30):                       # the agent may still be ending its last answer
        got = call("/chat", {"text": line})
        if got.get("ok") or "still answering" not in str(got.get("text")):
            break
        time.sleep(1)
    print(f"\n>>> {line}\n   ", got)
    until, mine = time.time() + wait, []
    while time.time() < until:
        time.sleep(2)
        mine = [c for c in call("/mission")["cards"] if c["who"] == "agent" and c["said"] == line]
        if mine and mine[-1]["state"] not in ("answering", "running") and mine[-1]["answer"]["seconds"] is not None:
            break
    if not mine:
        print("    no card")
        return
    card = mine[-1]
    print("    state:", card["state"], "|", card["outcome"])
    print("    model calls:", card["answer"]["model_calls"], card["answer"]["model_seconds"], "s")
    for c in card["calls"]:
        print("    call:", c["fn"], "->", c["state"], "|", c["why"] or "")
        for s in c["steps"]:
            if s["n"]:
                print("       step", s["n"], s["fn"], s["state"], s["took"], s["note"] or "")
    print("    said:", card["answer"]["words"])


if __name__ == "__main__":
    setup = None
    for _ in range(30):
        try:
            setup = call("/setup")
            break
        except OSError:
            time.sleep(1)
    if setup is None:
        sys.exit("no console at " + BASE + ": start it with  cd src && python console_demo.py")
    print("engine:", setup["engine"])
    for line in sys.argv[1:]:
        say(line)
