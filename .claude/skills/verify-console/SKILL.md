---
name: verify-console
description: Verify a change to the operator console or its agent (src/utils_console*.py, src/console_demo.py, src/agents/, src/templates/console.html) before saying it works. Use after editing any of them, or when asked to check the console, the agent, a plan, the rules or the Mission panel.
---

# Verify the operator console

Three levels. Do them in order and say which ones were done.

## 1. The tests (always; seconds; no Docker, no paid call)

```sh
cd src && python -m unittest discover -s tests
```

They fly a point-mass drone and a scripted model: the rules, plans, Mission cards, the follow distance, and
`test_no_intercept.py` (fails if flying up to the target comes back). A change of behaviour gets a test here.

## 2. The live agent on point masses (after a change to the agent, the catalog, the prompt or the tools)

The scripted model proves the code, not what the real model does with a tool's schema or the prompt.

```sh
cd src && python console_demo.py                      # http://localhost:8509/console, engine: point masses
python .claude/skills/verify-console/live_check.py "speed 50" "what are the height and speed limits?" \
       "fly to <a place of the state>, then home and land" "stop"
```

What to look for:

- a value outside a limit: refused by the rule with its reason, then sent again inside the limit (`instead`);
- a question: answered in words, nothing sent;
- several steps: ONE `create_plan`, every step `done`;
- `stop`: `hold()` with 0 model calls.

The places are the operator's (`src/configs/console_places.json` stands for the list in `console.json`): read them
from the state, do not assume A, B, C.

A server already running holds the code it was started with: restart it to see a change. Before restarting or sending
a command, check that nobody is in the middle of a session on it (the engine and what is flown: `GET
/api/console/read`); a restart ends a native or PX4 session and its run.

## 3. The engines (after a change to missions, controllers or the session server)

Started from the page's "New session", or `POST /api/console/new_session {"engine": "native" | "PX4"}`.

- `native` needs OpenGL; `PX4` needs Docker and the image `sitlserver`, and starts its own container `sitl_console`.
- Never touch a container this server did not start (`sitl_container` of `run_experiment.sh`, others).
- A run is written to `shared_runs/<n>/`: remove the ones a check made, keep the user's.

## The page

`src/templates/console.html` is checked in a browser: the controls, the Mission panel, the map. Tests do not cover it.

## Scope

A civil research simulation: following and observing a simulated target from a distance. Nothing that flies up to the
target, no payloads, no people as targets.
