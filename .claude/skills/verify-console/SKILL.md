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
- `stop`: `hold()` with 0 model calls;
- "if you get farther than 60 m from home, come back and land", then a flight out: ONE `when`, and the journal's
  `Rule n fires` with no model call after it;
- "follow it for 2 laps", then "how did the laps go?": the numbers of `GET /api/console/laps`, nothing invented.

The gains of `set_follow` are refused on point masses (no follow controller): to check them, and what `read_laps`
says of the frame, start a `native` session (level 3).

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

## The architecture page (after a change to the catalog, the limits, the HTTP entries or the prompt)

`architecture.html` at the root is a document beside the slides, not a part of the console: the page has no
Architecture panel and there is no `/api/console/architecture`. It is written from the code:

```
cd src && python console_architecture.py
```

A test fails while it is older than the code, or while a tool has no topic in `console_architecture.TOPICS`.
Look at it after a change: `chrome --headless=new --screenshot=out.png "file:///.../architecture.html#tools"`
(tabs: `#diagram`, `#tools`, `#limits`, `#api`, `#agent`).

## The demo video of the slides (when the page or what the agent shows has changed)

The demo slide of `slides_control.html` (`<section id="demo">`) plays `images/console_demo.mp4` with the poster
`images/console_demo_poster.jpg`; space plays it, leaving the slide pauses it. It is recorded in a headless Chrome on a
console of its own, so the operator's console on 8509 and the screen are not touched:

```
cd src && python console_demo.py 8519 8520          # in the background: its page's port, its sessions' port
cd .. && python .claude/skills/verify-console/record_demo.py --engine native --hold 5 --speed 1.5     images/console_demo.mp4 "облети квадрат 100 м; якщо відлетиш далі 120 м від дому — повертайся і сідай" "швидкість 50"
ffmpeg -y -ss 40 -i images/console_demo.mp4 -frames:v 1 -q:v 3 images/console_demo_poster.jpg
```

- The talk is about agents for Physical AI, not about drones: the spoken lines do not follow a target, and the slides'
  text has no drone or target wording (the console page still has it, and it is seen in the recording).
- Look at frames of the result (`ffmpeg -ss N ... -frames:v 1`) and read the session's journal: the slide's caption says
  what the recording shows, so it is rewritten when the agent did something else.
- Then end that console (a new session on `point masses` first, then stop its process) and remove the runs it wrote.
- It calls the paid model: two or three calls a line.

## The deck as Google Slides (when asked to put the slides on Google Drive)

```
python .claude/skills/verify-console/deck_to_pptx.py slides_control.html <scratchpad>/deck.pptx
```

One full picture a slide (the look is kept, the text is not editable; the slide's words are in the speaker notes), and
the demo slide is its poster, not a video. Look at a few of the pictures before the upload: a broken style shows here.
The .pptx is uploaded with the Drive connector (it becomes Google Slides), or by hand.

- Say WHICH Google account the connector writes to BEFORE the upload (the owner of any file it lists), and ask when it
  is not the user's personal one. The connector can be signed in to a work account.
- A file that landed in the wrong account: share it with the right one, open `.../presentation/d/<id>/copy` in the
  Chrome where that account is signed in, then trash the original.

## The map's place (when the anchor of `configs/console.json` changes, or a place is being chosen)

`map_shots.py` writes the console's map as JPEGs (overview, top, chase) from a headless Chrome, with no model call:

```
cd src && python console_demo.py 8519 8520
cd .. && python .claude/skills/verify-console/map_shots.py out_folder --anchor 47.5055,19.0408 --anchor <lat,lon> ...
```

`--anchor` moves the page only, so several places are compared without a restart; without it the config's anchor is
drawn. Look that the 3D tiles hold volume there, and that home, the target's start and the places lie on open flat
ground (the flight knows no globe: what stands higher than the flight is flown through on the picture). The heights
of a console session are in `configs/console.json` (`defaults.takeoff_height_m`, `defaults.target_height_m`, 60 m:
above the roofs of the map).

## Scope

A civil research simulation: following and observing a simulated target from a distance. Nothing that flies up to the
target, no payloads, no people as targets.
