# Agentic Control in Physical AI: A Dual-Loop Framework for UAV Target Pursuit

**A drone follows a moving target by camera, from a distance. An AI agent tunes its controller between flights.**

<sub>D. Ryabokon · Institute of Information Technologies and Systems, NAS of Ukraine · [paper](paper/paper.pdf) · [slides](slides.html) · [slides: agentic control](slides_control.html)</sub>

---

## The problem

**Keep a fast target in the center of the frame, from 30 m, and never come nearer than 15 m.**

Fixed PID gains cannot fit every turn: too soft, the target escapes; too hard, the drone shakes.

A lap counts when the target has been kept between 15 and 60 m for 30 s without a break. Nearer than 15 m the drone
only backs away, and the lap fails. The numbers are in [`src/configs/config_air.py`](src/configs/config_air.py).

---

## The idea: two loops

![The full cycle: real-time update loop in flight, post-experiment offline loop with the AI agent](images/Agentic_AI_cycle_general.png)

- **Real-time loop:** small safe corrections during the flight.
- **Offline loop:** the AI agent reads the flight log and sets better gains for the next flight.

---

## What the agent does

![The agent reads the logs, analyzes them with tools, reasons, and updates the parameters](images/Agentic_AI_cycle_feedback_loop.png)

**Read the logs → analyze with tools → find the cause → update the gains.**

---

## Demo

[![Run 107: the onboard camera keeps the target in view — click to play](images/demo_poster.jpg)](shared_runs/107/video_large.mp4)

<sub>Run 107, 10 laps, recorded under the earlier lap rule (see the note under the table) · click to play</sub>

---

## Result: the system reaches a working region

| Run | Mission | Laps done | Mean error (hor / ver) | Duration |
|---|---|---|---|---|
| 104 | 3 laps, start `Kp = 0.15` | 2 / 3 · 67% | 0.056 / 0.126 | 184 s |
| 105 | 3 laps | 3 / 3 · 100% | 0.038 / 0.136 | 194 s |
| 106 | 3 laps | 1 / 3 · 33% | 0.032 / 0.112 | 284 s |
| **107** | **10 laps** | **8 / 10 · 80%** | 0.045 / 0.139 | 713 s |
| **108** | **10 laps** | **7 / 10 · 70%** | 0.038 / 0.134 | 712 s |

<sub>Runs 104–107: each starts from the gains left by the previous run · 108: a second long check · paper, Table I · logs in [`shared_runs/`](shared_runs/)</sub>

**These runs were flown under an earlier lap rule.** Until 2026-12 a lap was done when the drone had come close to the
target (4 to 7 m in these runs); the paper calls it an intercepted lap. That rule, and the code that flew it, are removed
from this repository: the drone now follows from 30 m and never flies up to the target. The table and the logs are kept
as they were recorded; runs under the follow rule are still to be flown, so the table says nothing yet about how well
the distance is held.

- **A few flights, not thousands:** 4 flights to reach 8 of 10 laps on a 10-lap mission; 7 of 10 on the next.
- **Reasons beyond one metric:** run 106 had the lowest error but finished 1 of 3 laps; the agent reads the whole flight, not one number.
- **Every step is replayable:** gains, logs and plots of each run are kept.

---

## Why it matters

**We do not replace the controller with a neural network. We automate the engineer who tunes it.**

- **Safe by design**<br>The LLM never flies. The fast loop keeps hard limits on every gain.
- **No training**<br>No reward design, no thousands of simulated runs; it learns from the flight logs.
- **Explainable**<br>Every change comes with a reason and can be checked and replayed.
- **Fits what exists**<br>Standard PID and PX4 stay as they are; only their gains are tuned.

**Next:** runs under the follow rule, a controlled baseline comparison, real drones.

---

<details><summary><b>Run it yourself</b></summary>

Needs Docker (the SITL environment) and Python 3.10+.

| What | Run |
|---|---|
| One flight | `./run_experiment.sh` |
| Agent campaign: fly, analyze, retune, repeat | `./run_experiment_agent.sh --num_runs 3 --cycles 5` |
| Summary and lap table of a run | `cd src && python utils_experiment_analysis.py ../shared_runs/` |
| Plots of a run: path, errors, gains | `python utils_experiment_analysis.py ../shared_runs/ --scientific` |
| Convergence across runs | `python utils_experiment_analysis.py ../shared_runs/ --convergence --exp-min 104 --exp-max 108` |
| Operator console: one drone commanded live by buttons, a typed or spoken line, or a terminal | `./run_experiment.sh --mission console`, then `http://localhost:8509/console` |
| The console's own server: a session is started from the page on a chosen engine: point masses (no flight, the rules and the dialogue), native (the experiment on its own controller), PX4 (the experiment on PX4 SITL in Docker, image `sitlserver`) | `cd src && python console_demo.py`, then `http://localhost:8509/console` |
| The tests (no Docker): the follow distance, the console's rules, plans and Mission cards | `cd src && python -m unittest discover -s tests` |

All runs, logs and plots: [`shared_runs/`](shared_runs/).
</details>

---

## Agentic control: a task by a line

A typed or spoken line becomes a plan, and the console flies it.

- **One catalog.** A button, the agent and a terminal send the same commands; the rules that refuse are code, not the model. A parameter's limits are declared in its catalog entry: the rule refuses by them and the agent's tool states them ([`src/utils_console.py`](src/utils_console.py)).
- **An agent is a prompt and a list of tools.** `Agent(console, prompt_path=PROMPT, tools=TOOLS)`: its instructions are a text file ([`src/agents/agent_console.md`](src/agents/agent_console.md)), its tools are the catalog's commands named.
- **The agent plans, the console flies.** "Fly to A, find the target and follow it, then come home and land" is one `create_plan`: checked whole before it starts, flown step by step, each step checked again when its turn comes. No model call in flight ([`src/utils_console_agent.py`](src/utils_console_agent.py)).
- **The agent sets a rule, the console watches.** "If the target comes nearer than 25 m, go home and land" is one `when`: a condition and the steps. The console checks it every frame and fires the steps through the same rules; no model call then either. STOP removes the rules.
- **Measure, change, fly, compare.** The console measures each lap of following (`read_laps`); `set_follow` changes the follow distance, the hold time and the follow controller's gains, inside the outer loop's bounds. The agent says whether it got better by the laps' numbers, not by its own word.
- **Every step is shown.** The Mission panel: the line, how the agent read it (why a plan, why a rule), the tools it called, a row a step, why a step ended early ([`src/utils_console_mission.py`](src/utils_console_mission.py)).
- **Nothing is hidden.** [`architecture.html`](architecture.html): the diagram, what can be asked for (every tool of the catalog, by topic), the limits, the HTTP entries, the agent's prompt. It is written from the code (`cd src && python console_architecture.py`), and a test fails when it is out of date.
- **STOP is code.** It never waits for a model.

A flight to a point keeps the follow's minimum distance from the target too: it is refused if it would pass nearer, and holds if the target comes that near on the way.

---

## Scope

A civil research project: following and observing a simulated target from a distance, and tuning the controller that
does it. Interception was removed in 2026-12 (the guidance law that steers into a target, the flights to the target's
own position, the lap that ended by coming close); `src/tests/test_no_intercept.py` fails if it comes back. Weapons,
payloads and people as targets are out of scope.
