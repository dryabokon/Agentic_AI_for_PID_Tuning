"""Write architecture.html: what the operator console is made of, as one page beside the slides.

    cd src && python console_architecture.py        # writes ../architecture.html

The page is not a part of the console: it is a document, opened as a file. Its tabs: the diagram, the tools by topic
(what can be asked for), the limits, the HTTP entries, the agent's prompt. The names, the parameters, their bounds, the
limits, the entries and the prompt are read from the code (utils_console.COMMANDS, configs/console.json,
utils_console.API, agents/agent_console.md); only the topics, a short line and an example for each tool are written
here. A test (tests/test_console_tools.py) fails when a tool has no topic or the page is older than the code.
"""
import html
from pathlib import Path

import utils_console
import utils_console_agent

HERE = Path(__file__).resolve().parent
PAGE = HERE.parent / "architecture.html"
PROMPT = HERE / "agents" / "agent_console.md"

# topic -> (what it is about, [(tool, what it is for in a few words, a line the operator may say)])
TOPICS = [
    ("Flight", "Where the drone flies. Each of these may be a step of a plan.", [
        ("takeoff", "Take off and hold", "take off"),
        ("go_to", "Fly to a place, a point beside it, or metres from the start", "fly to the fountain"),
        ("move", "Move by metres from where the drone is", "20 metres forward"),
        ("fly_circuit", "Fly a figure: a square, a rectangle, a triangle", "three squares of 50 m"),
        ("return_home", "Fly back over the start point", "come home"),
        ("land", "Land here", "land"),
        ("end_session", "Land and end the session; the run's report is written", "that is all for today"),
    ]),
    ("The target", "Find the target, keep it in the camera at a distance, measure how well it was kept.", [
        ("find_target", "Turn in place until the camera sees the target", "find the target"),
        ("follow", "Follow the target by the camera at the follow distance", "keep behind it"),
        ("run_laps", "Follow for several laps; each lap is measured", "fly three laps of following"),
        ("set_follow", "The follow distance, the hold time, the controller's gains", "follow from 40 metres"),
        ("read_laps", "Read the laps flown: seconds, distance kept, target in the frame", "how did the last lap go?"),
    ]),
    ("Plans and rules", "Several commands as one task, and commands that wait for a condition.", [
        ("create_plan", "Several steps in a row: checked whole before the start, flown step by step",
         "fly to A, find the target, follow it, then home and land"),
        ("when", "A rule the console watches in flight: when the condition comes true, its steps are flown",
         "if you get farther than 120 m from home, come back and land"),
        ("remove_rule", "Remove a rule, or all of them", "forget that rule"),
    ]),
    ("Stop and settings", "Done at once, also while something is flown.", [
        ("hold", "Stop what is flown, empty the queue, remove the rules, hold", "stop"),
        ("set_speed", "The drone's top speed", "speed 10"),
        ("camera_pitch", "Tilt the camera", "camera 30 degrees down"),
        ("read_state", "Read the state: the drone, the target, what is flown, the rules, the limits", "where are you?"),
    ]),
    ("Places", "The operator's named points on the map.", [
        ("add_place", "Name a place, or move the one of that name", "call this point B"),
        ("rename_place", "Rename a place", "rename B to Gate"),
        ("remove_place", "Remove a place", "remove Gate"),
    ]),
    ("The red side", "The target itself: led by a person, to try the drone.", [
        ("set_target_speed", "The target's speed", "target speed 5"),
        ("reset_target", "Put the target back at its start", "reset the target"),
        ("target", "Steer the target by hand, from the keyboard", "keys W A S D X on the page"),
    ]),
]

KINDS = {"flight": "flight: queued, flown by the console", "now": "now: done at once", "set": "set: changes what the console keeps",
         "read": "read: changes nothing"}

# the limits of configs/console.json that are not a parameter's bounds: key -> (words, unit)
WHOLE = {"area_radius_m": ("The flight area: a circle around the start point, radius", "m"),
         "queue_max": ("Commands waiting in the queue, at most", ""),
         "places_max": ("Named places, at most", ""),
         "rules_max": ("Rules set at one time, at most", ""),
         "rule_fires_max": ("Times one repeating rule may fire", "")}

REFUSALS = [
    ("A parameter outside its bounds", "the allowed value nearest to what was asked"),
    ("A flight that ends outside the area", "the point on the area's edge, on the same course"),
    ("A flight that passes nearer to the target than the smallest follow distance", "none: the drone never flies up to the target"),
    ("A plan or a rule with a step that would be refused", "the whole plan is refused before it starts, with the step named"),
    ("More commands, places or rules than the console keeps", "none"),
]

CSS = """
:root { --bg:#f4f4f2; --stage:#fff; --ink:#1c1c1c; --muted:#6b6b6b; --accent:#1f5fbf; --line:#dcdcd8; --soft:#f1f1ef;
  --warn:#c8551b; --panel:#111; --mark:#f2b90c; }
* { box-sizing:border-box; margin:0; padding:0; }
body { background:var(--bg); color:var(--ink); font:16px/1.45 "Segoe UI",system-ui,-apple-system,Helvetica,Arial,sans-serif; }
code, pre, .mono { font-family:Consolas,"Cascadia Mono","Courier New",monospace; }
header { background:var(--stage); border-bottom:1px solid var(--line); position:sticky; top:0; z-index:5; }
.in { max-width:1180px; margin:0 auto; padding:0 28px; }
header .in { display:flex; align-items:center; gap:28px; height:60px; }
header b { font-size:18px; white-space:nowrap; }
nav { display:flex; gap:4px; height:100%; }
nav a { display:flex; align-items:center; padding:0 16px; color:var(--muted); text-decoration:none; font-weight:600;
  border-bottom:3px solid transparent; cursor:pointer; }
nav a:hover { color:var(--ink); }
nav a.on { color:var(--accent); border-bottom-color:var(--accent); }
main { padding:34px 0 80px; }
section { display:none; }
section.on { display:block; }
h1 { font-size:30px; margin-bottom:6px; }
.lead { color:var(--muted); font-size:18px; margin-bottom:28px; max-width:860px; }
h2 { font-size:20px; margin:0 0 4px; }
.sub { color:var(--muted); margin-bottom:12px; }

/* the diagram */
.dia { display:grid; grid-template-columns:1fr 290px; gap:26px; align-items:stretch; }
.layer { background:var(--stage); border:1px solid var(--line); border-left:6px solid var(--accent); border-radius:0 10px 10px 0;
  padding:16px 20px; }
.layer.go { cursor:pointer; }
.layer.go:hover { border-color:var(--accent); }
.layer > i { display:block; font-style:normal; font-size:12px; letter-spacing:.08em; text-transform:uppercase; color:var(--muted); }
.layer > b { display:block; font-size:21px; margin:2px 0 4px; }
.layer > span { display:block; color:var(--muted); }
.trio { display:flex; gap:10px; margin-top:12px; }
.trio div { flex:1; background:var(--soft); border-radius:8px; padding:10px 12px; }
.trio b { display:block; font-size:15px; }
.trio span { display:block; font-size:13px; color:var(--muted); margin-top:2px; }
.trio .hot { background:#e8f0fc; }
.arrow { text-align:center; color:var(--muted); font-size:13px; padding:5px 0; }
.arrow::before { content:"↓"; font-size:20px; margin-right:8px; color:var(--accent); }
.chips { display:flex; flex-wrap:wrap; gap:8px; margin-top:10px; }
.chip { font-size:13px; background:var(--soft); border-radius:20px; padding:3px 12px; }
.chip b { color:var(--accent); }
.side { display:flex; flex-direction:column; gap:14px; }
.side .layer { border-left-color:var(--mark); }
.side .layer.dark { background:var(--panel); border-color:var(--panel); border-left-color:var(--mark); }
.side .layer.dark b { color:#fff; } .side .layer.dark span { color:#c9c9c2; }
.three { display:grid; grid-template-columns:repeat(3,1fr); gap:24px; margin-top:30px; }
.three div { border-top:2px solid var(--line); padding-top:12px; }
.three b { display:block; font-size:18px; } .three span { color:var(--muted); }

/* the tools */
.topic { background:var(--stage); border:1px solid var(--line); border-radius:10px; padding:20px 24px 10px; margin-bottom:18px; }
table { width:100%; border-collapse:collapse; }
td, th { text-align:left; padding:10px 12px 10px 0; border-top:1px solid var(--line); vertical-align:top; }
th { font-size:12px; letter-spacing:.06em; text-transform:uppercase; color:var(--muted); font-weight:600; border-top:none; }
td.name { font-family:Consolas,"Cascadia Mono",monospace; font-weight:700; white-space:nowrap; width:170px; }
td.say { color:var(--accent); width:300px; }
td.say::before { content:"«"; } td.say::after { content:"»"; }
td.keys::before, td.keys::after { content:""; }
.params { display:block; font:13px Consolas,"Cascadia Mono",monospace; color:var(--muted); margin-top:3px; }
.tag { display:inline-block; font-size:11px; border:1px solid var(--line); border-radius:4px; padding:0 6px; color:var(--muted);
  margin-left:6px; vertical-align:1px; font-family:"Segoe UI",sans-serif; font-weight:400; }
.tag.no { border-color:var(--warn); color:var(--warn); }
.legend { color:var(--muted); font-size:14px; margin:-12px 0 20px; }
.card { background:var(--stage); border:1px solid var(--line); border-radius:10px; padding:20px 24px 12px; margin-bottom:18px; }
.cols { display:grid; grid-template-columns:1fr 1fr; gap:18px; }
td.num { font-family:Consolas,"Cascadia Mono",monospace; white-space:nowrap; text-align:right; padding-right:0; }
td.m { font-family:Consolas,"Cascadia Mono",monospace; font-weight:700; width:60px; }
td.m.post { color:var(--warn); }
td.path { font-family:Consolas,"Cascadia Mono",monospace; white-space:nowrap; width:270px; }
pre.prompt { white-space:pre-wrap; font-size:14px; line-height:1.55; }
@media (max-width:900px) { .dia, .cols, .three { grid-template-columns:1fr; } td.say { width:auto; } }
"""

JS = """
const tabs = [...document.querySelectorAll('nav a')];
function show(name) {
  if (!document.getElementById(name)) name = 'diagram';
  tabs.forEach(a => a.classList.toggle('on', a.dataset.tab === name));
  document.querySelectorAll('section').forEach(s => s.classList.toggle('on', s.id === name));
  try { history.replaceState(null, '', '#' + name); } catch (e) {}
  scrollTo(0, 0);
}
document.querySelectorAll('[data-tab]').forEach(el => el.addEventListener('click', () => show(el.dataset.tab)));
show(location.hash.slice(1) || 'diagram');
"""


def esc(value):
    return html.escape(str(value))


def span(param):
    """A bounded parameter's allowed values, in words."""
    unit = f" {param['unit']}" if param.get("unit") else ""
    return f"{param['min']:g} to {param['max']:g}{unit}"


def build():
    limits = utils_console.load_config()["limits"]
    catalog = {entry["name"]: entry for entry in utils_console.catalog(limits)}
    agent_tools = set(utils_console_agent.TOOLS)
    kinds = {kind: sum(1 for entry in catalog.values() if entry["kind"] == kind) for kind in KINDS}
    commands = len(catalog) - kinds["read"]

    # ---- the diagram
    chips = "".join(f'<span class="chip"><b>{kinds[kind]}</b> {esc(words)}</span>' for kind, words in KINDS.items())
    diagram = f"""
<h1>From a line to a flight</h1>
<p class="lead">The operator says what to do. The agent turns the line into commands of one catalog. The console's code
checks them and flies them. The model proposes; the code decides.</p>
<div class="dia">
  <div>
    <div class="layer go" data-tab="api"><i>Who asks</i><b>Three ways in, one entry</b>
      <div class="trio">
        <div><b>The page</b><span>buttons, the map, STOP</span></div>
        <div class="hot"><b>A line → the agent</b><span>typed or spoken; Claude with {len(agent_tools)} tools</span></div>
        <div><b>A terminal</b><span>HTTP, the same commands</span></div>
      </div></div>
    <div class="arrow">a command of the catalog, with its author</div>
    <div class="layer go" data-tab="tools"><i>What can be asked for</i><b>One catalog: {commands} commands, {kinds['read']} reads</b>
      <span>The agent's tools are built from it: a tool is not described twice.</span>
      <div class="chips">{chips}</div></div>
    <div class="arrow">checked before anything moves</div>
    <div class="layer go" data-tab="limits"><i>What is allowed</i><b>The rules are code</b>
      <span>Bounds, the area, the distance to the target. A refusal carries its reason and the allowed alternative.</span></div>
    <div class="arrow">accepted</div>
    <div class="layer"><i>Who flies</i><b>The console, with no model call in flight</b>
      <div class="trio">
        <div><b>The queue</b><span>one command flown, the next waits</span></div>
        <div><b>A plan</b><span>step by step; each step checked again</span></div>
        <div><b>The rules «when»</b><span>watched every frame; fire by themselves</span></div>
      </div></div>
    <div class="arrow">setpoints</div>
    <div class="layer"><i>What is flown</i><b>One console, three engines</b>
      <div class="trio">
        <div><b>point masses</b><span>the rules and the dialogue, no flight</span></div>
        <div><b>native</b><span>the experiment: scene, camera, PID</span></div>
        <div><b>PX4</b><span>PX4 SITL in Docker</span></div>
      </div></div>
  </div>
  <div class="side">
    <div class="layer dark"><i>Always</i><b>STOP</b><span>The button and the word «stop» hold by code. The model is not asked;
      what it was answering is not sent.</span></div>
    <div class="layer go" data-tab="agent"><i>The agent</i><b>A prompt file and named tools</b><span>Model {esc(utils_console.load_config().get("agent", {}).get("model", "Claude"))}.
      At most {utils_console_agent.MAX_STEPS} model calls a line. It reads the state and the laps; it cannot steer the target.</span></div>
    <div class="layer"><i>What is seen</i><b>The journal → Mission cards</b><span>The line, how the agent read it, the tools it
      called, each step and why it ended, the answer.</span></div>
  </div>
</div>
<div class="three">
  <div><b>Safety is not in the prompt</b><span>The model cannot send what the rules refuse.</span></div>
  <div><b>The model is not in the loop</b><span>It plans before the start; the flight is the console's.</span></div>
  <div><b>Everything is explained</b><span>Every call, every step, every refusal has its line.</span></div>
</div>"""

    # ---- the tools, by topic
    topics = []
    for title, about, tools in TOPICS:
        rows = []
        for name, what, line in tools:
            entry = catalog[name]
            params = []
            for param in entry["params"]:
                if param["name"] == "then":             # every flight command's own: queue it instead of replacing
                    continue
                params.append(esc(param["name"]) + ("" if param["required"] else "?")
                              + (f" [{esc(span(param))}]" if "min" in param else ""))
            tags = f'<span class="tag">{esc(entry["kind"])}</span>'
            if name in utils_console.PLAN_STEPS:
                tags += '<span class="tag">plan step</span>'
            if name not in agent_tools:
                tags += '<span class="tag no">not the agent\'s</span>'
            cell = "say" if name in agent_tools else "say keys"
            rows.append(f'<tr><td class="name">{esc(name)}</td><td>{esc(what)}{tags}'
                        + (f'<span class="params">{" · ".join(params)}</span>' if params else "")
                        + f'</td><td class="{cell}">{esc(line)}</td></tr>')
        topics.append(f'<div class="topic"><h2>{esc(title)}</h2><p class="sub">{esc(about)}</p><table>'
                      '<tr><th>Tool</th><th>What it does</th><th>The operator says</th></tr>' + "".join(rows) + "</table></div>")
    tools_tab = f"""
<h1>What can be asked for</h1>
<p class="lead">{len(catalog)} tools in {len(TOPICS)} topics. A button, a terminal and the agent call the same ones.</p>
<p class="legend">name? is an optional parameter · [..] is what the rules allow · flight: queued and flown · now: done at once ·
set: kept by the console · read: changes nothing</p>
{"".join(topics)}"""

    # ---- the limits
    bounded = "".join(f'<tr><td class="name">{esc(entry["name"])}</td><td>{esc(param["name"])}</td>'
                      f'<td class="num">{esc(span(param))}</td></tr>'
                      for entry in catalog.values() for param in entry["params"] if "min" in param)
    whole = "".join(f'<tr><td>{esc(words)}</td><td class="num">{limits[key]:g}{" " + unit if unit else ""}</td></tr>'
                    for key, (words, unit) in WHOLE.items())
    plan = (f'<tr><td>Steps of a plan or of a rule, as written</td><td class="num">1 to {utils_console.PLAN_MAX}</td></tr>'
            f'<tr><td>Steps a plan flies, its repeats written out</td><td class="num">{utils_console.PLAN_FLOWN}</td></tr>'
            f'<tr><td>Times a repeat may run</td><td class="num">2 to {utils_console.REPEAT_MAX}</td></tr>'
            f'<tr><td>Model calls for one line of the operator</td><td class="num">{utils_console_agent.MAX_STEPS}</td></tr>')
    conditions = "".join(f'<tr><td class="name">{esc(name)}</td><td>{esc(words.format(metres=float("nan"), seconds=float("nan")).replace("nan", "N"))}</td></tr>'
                         for name, (_, words) in utils_console.CONDITIONS.items())
    refusals = "".join(f"<tr><td>{esc(what)}</td><td>{esc(instead)}</td></tr>" for what, instead in REFUSALS)
    limits_tab = f"""
<h1>The limits</h1>
<p class="lead">Kept in configs/console.json and checked by the console's code for every author: a button, a terminal, the
agent, a rule. The model sees them as the bounds of its tools, and cannot pass them.</p>
<div class="card"><h2>What is refused</h2><p class="sub">A refusal is an answer: the reason, and what would be allowed.</p>
  <table><tr><th>Refused</th><th>Offered instead</th></tr>{refusals}</table></div>
<div class="cols">
  <div class="card"><h2>The console as a whole</h2><p class="sub">The area, the queue, plans, rules, the agent.</p>
    <table>{whole}{plan}</table></div>
  <div class="card"><h2>Conditions of a rule</h2><p class="sub">What «when» can wait for. N is the number given with the rule.</p>
    <table>{conditions}</table></div>
</div>
<div class="card"><h2>Bounds of parameters</h2><p class="sub">The smallest follow distance cannot be set lower by anyone.</p>
  <table><tr><th>Tool</th><th>Parameter</th><th style="text-align:right">Allowed</th></tr>{bounded}</table></div>"""

    # ---- the HTTP entries
    entries = "".join(f'<tr><td class="m{" post" if method == "POST" else ""}">{method}</td><td class="path">{esc(path)}</td>'
                      f'<td>{esc(what)}</td></tr>' for path, (method, what) in utils_console.API.items())
    api_tab = f"""
<h1>The HTTP entries</h1>
<p class="lead">The page uses nothing else. A terminal can do everything a button can: a command is one POST.</p>
<div class="card"><table><tr><th></th><th>Path</th><th>What it is for</th></tr>{entries}</table></div>
<div class="card"><h2>A command from a terminal</h2><p class="sub">The same entry the buttons and the agent use.</p>
<pre class="prompt">curl -X POST localhost:8509/api/console/command -H "Content-Type: application/json" \\
     -d '{{"name": "go_to", "params": {{"place": "A"}}}}'

curl -X POST localhost:8509/api/console/check   ...     # the rules' verdict only: nothing changes
curl localhost:8509/api/console/read                    # the state, as the agent is given it</pre></div>"""

    # ---- the agent
    stop = " · ".join(sorted(utils_console_agent.STOP_WORDS))
    agent_tab = f"""
<h1>The agent</h1>
<p class="lead">A prompt file and a list of tool names: agent = Agent(console, prompt_path=PROMPT, tools=TOOLS).
The tools' descriptions and bounds come from the catalog. Each line of the operator ends with the console's state.</p>
<div class="card"><h2>Words that never reach the model</h2><p class="sub">They hold by code: {esc(stop)}</p></div>
<div class="card"><h2>The prompt: agents/{esc(PROMPT.name)}</h2><p class="sub">Word for word.</p>
<pre class="prompt">{esc(PROMPT.read_text(encoding="utf-8").strip())}</pre></div>"""

    names = [("diagram", "Diagram", diagram), ("tools", "Tools", tools_tab), ("limits", "Limits", limits_tab),
             ("api", "API", api_tab), ("agent", "Agent", agent_tab)]
    nav = "".join(f'<a data-tab="{ident}">{title}</a>' for ident, title, _ in names)
    body = "".join(f'<section id="{ident}">{content}</section>' for ident, _, content in names)
    return f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Operator console: architecture</title>
<!-- Written by src/console_architecture.py from the code: do not edit by hand -->
<style>{CSS}</style>
</head>
<body>
<header><div class="in"><b>Operator console · architecture</b><nav>{nav}</nav></div></header>
<main><div class="in">{body}</div></main>
<script>{JS}</script>
</body>
</html>
"""


if __name__ == "__main__":
    PAGE.write_text(build(), encoding="utf-8", newline="\n")
    print("written:", PAGE)
