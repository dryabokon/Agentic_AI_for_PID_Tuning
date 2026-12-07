"""The operator console: one catalog of commands for the drone, taken from a button, a terminal or an agent alike.

    a button / a typed or spoken line (the agent) / curl   ->   Console.command()   ->   the rules   ->   the mission loop

Everything a caller may ask for is an entry of COMMANDS; what is refused is decided here, in code, with the reason and,
where there is one, the allowed value (`instead`). A command is only accepted by the caller's thread: it is flown by the
experiment's own thread (Console.run / Console.pump), which calls the methods the experiment already has (MissionManager,
the planners). Nothing here computes a flight.

    flight commands   one at a time. A new one replaces what is flown (the running loop is interrupted) unless it is
                      sent with then=true: then it waits for its turn.
    now commands      done at the next frame, whatever is flown (a speed, the camera, the target, hold).
    set commands      done at once: they change the console's own data only (the named places).
    hold              STOP: empties the queue and interrupts what is flown; needs no model and no confirmation.

    a plan            create_plan: several flight commands in a row as one flight. It is data (steps of PLAN_STEPS, a
                      step named repeat for the same steps several times), checked whole before it starts on a copy of
                      the drone's state (_steps), and led by the console: each step goes through the rules again when
                      its turn comes, from where the drone then is. Whatever ends a step before its end ends the plan;
                      a plan is never resumed. No model is called while it is flown.
    following         set_follow changes how the target is followed (the distance, the hold time, the follow
                      controller's gains); each lap of a follow is measured here as it is flown (pump) and read with
                      read_laps: what was changed and what came of it are both the console's own numbers.
    a rule            when: a condition on what read_state knows (the target nearer or farther than, lost, seen, the
                      drone far from home) and the steps flown when it comes true. The console watches it every frame
                      while the drone is in the air; what it fires is a command as any other, through the same rules.
                      A hold that a person, the agent or a terminal sends removes the rules: after STOP nothing
                      starts by itself. No model is called when a rule fires.
    geometry          computed here, not by whoever asks: "20 m north of A" is go_to(place, bearing, distance),
                      "forward 30 m" is move. A flight to a point never passes nearer to the target than the follow's
                      minimum distance, and holds if the target comes that near on the way.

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
PLACES = Path(__file__).resolve().parent / "configs" / "console_places.json"      # the places as the operator left them
AUTHORS = ("operator", "agent", "cli", "system")
CIRCUITS = ("square", "rect", "triangle", "star", "hexagon", "eight", "clover", "back_forth", "up_down")
TARGET_CIRCUITS = ("clover", "eight")
RECENT_S, RECENT_MAX = 60.0, 20
BODY = {"forward": 0.0, "right": 90.0, "back": 180.0, "left": 270.0}          # deg clockwise from the drone's nose
COMPASS = {"north": 0.0, "east": 90.0, "south": 180.0, "west": 270.0}
DIRECTIONS = tuple(BODY) + tuple(COMPASS) + ("up", "down")
PLAYER = ("target",)      # the red player's own: never an agent's tool, and too many to record (a held key)
PLAN_STEPS = ("takeoff", "go_to", "move", "fly_circuit", "find_target", "follow", "run_laps", "return_home", "land")
PLAN_MAX, PLAN_FLOWN, REPEAT_MAX = 12, 40, 10      # steps as written, steps once the repeats are written out, times
HOME = "home"                                      # the start point: a place nobody names or removes
# a rule's condition -> what it needs (metres / seconds / nothing) and its words
CONDITIONS = {"target_nearer": ("metres", "the target is nearer than {metres:g} m"),
              "target_farther": ("metres", "the target is farther than {metres:g} m"),
              "target_lost": ("seconds", "the camera has not seen the target for {seconds:g} s"),
              "target_seen": (None, "the camera sees the target"),
              "far_from_home": ("metres", "the drone is farther than {metres:g} m from home")}
LOST_S = 3.0                                       # target_lost with no seconds
# set_follow's name of a gain -> the follow controller's own (configs/PID_params_follow_me.py). Their bounds in COMMANDS
# are the outer loop's (utils_agentic_outer_loop.GAIN_BOUNDS): what an agent may set here is what it may set there
GAINS = {"kp_hor": "PID_kp_hor", "kd_hor": "PID_kd_hor", "kp_ver": "PID_kp_ver", "kd_ver": "PID_kd_ver",
         "kp_fwd": "PID_kp_fwd", "kd_fwd": "PID_kd_fwd", "filter": "alpha_filter", "filter_fwd": "alpha_filter_fwd"}
KP, KD, FILTER = (0.1, 2.5, ""), (0.0, 0.5, ""), (0.02, 0.3, "")
LAPS_KEPT, LAPS_READ = 50, 10                      # laps the console keeps, laps read_laps gives
REACHED = 1.1                                      # a lap has come to the follow distance within this share of it

# name -> (title, kind, {parameter: (kind, required, help[, (least, most, unit)])})
# least and most of a number: a number, or the name of one of the limits (configs/console.json): the rule that refuses
# and what the agent and the page are told are this one entry
# kind of a command: flight (one at a time) / now (at the next frame) / set (at once: the console's own data);
# of a parameter: number / integer / circuit / target_circuit / direction / place / text / steps / condition / rule_steps
COMMANDS = {
    "takeoff": ("Take off and hold", "flight", {}),
    "find_target": ("Turn in place, climbing to the search height, until the camera sees the target; then hold facing it",
                    "flight", {
        "seconds": ("number", False, "give up after this long (default: defaults.find_seconds)", (5.0, 120.0, "s"))}),
    "follow": ("Follow the target by the camera at the follow distance, until it has been held there or is lost",
               "flight", {}),
    "run_laps": ("Follow the target for several laps: before each lap the target is put ahead of the drone", "flight", {
        "laps": ("integer", True, "how many laps", (1, "laps_max", "laps"))}),
    "fly_circuit": ("Fly a figure from where the drone is", "flight", {
        "name": ("circuit", True, "the figure"),
        "radius": ("number", False, "its size, metres (default: defaults.circuit_radius_m)",
                   ("radius_min_m", "radius_max_m", "m")),
        "laps": ("integer", False, "how many times (default 1)", (1, "laps_max", "laps"))}),
    "go_to": ("Fly to a point and hold there: a named place, a point beside a place, or metres from the start point",
              "flight", {
        "place": ("place", False, "a named place (the state lists them; home is the start point)"),
        "bearing": ("number", False, "with place and distance: the point lies this way from the place, deg clockwise "
                                     "from north"),
        "distance": ("number", False, "with place and bearing: level metres from the place", (0.0, "move_max_m", "m")),
        "east": ("number", False, "metres east of the start point (with north, instead of place)"),
        "north": ("number", False, "metres north of the start point"),
        "height": ("number", False, "metres up (default: the drone's own)", ("height_min_m", "height_max_m", "m"))}),
    "move": ("Move by metres from where the drone is, and hold there", "flight", {
        "direction": ("direction", True, "forward / back / left / right: by the drone's nose; north / south / east / "
                                         "west; up / down"),
        "distance": ("number", True, "metres", ("move_min_m", "move_max_m", "m"))}),
    "create_plan": ("Fly a plan: several commands in a row, checked whole before it starts, flown step by step",
                    "flight", {
        "steps": ("steps", True, "the commands in order, each {name, params}; name is one of " + ", ".join(PLAN_STEPS) +
                                 ", or repeat with params {times, steps} for the same steps several times")}),
    "return_home": ("Fly back over the start point and hold there", "flight", {}),
    "land": ("Land here", "flight", {}),
    "end_session": ("Land and end the session: the run's report is written", "flight", {}),
    "hold": ("Stop what is flown, empty the queue, remove the rules and hold", "now", {}),
    "set_speed": ("Set the drone's top speed", "now", {
        "speed": ("number", True, "metres per second", ("speed_min", "speed_max", "m/s"))}),
    "set_follow": ("Set how the target is followed: the distance, the hold time, the follow controller's gains. "
                   "Only what is named changes", "now", {
        "distance": ("number", False, "the follow distance, metres: the drone keeps the target this far",
                     ("follow_distance_min_m", "follow_distance_max_m", "m")),
        "hold_seconds": ("number", False, "how long the target is kept at the distance for a lap to count",
                         ("follow_hold_min_s", "follow_hold_max_s", "s")),
        "kp_hor": ("number", False, "left and right (the turn that keeps the target in the middle of the frame): the "
                                    "gain, more is quicker and less steady", KP),
        "kd_hor": ("number", False, "left and right: the damping, more is steadier", KD),
        "kp_ver": ("number", False, "up and down (the climb that keeps the target in the middle): the gain", KP),
        "kd_ver": ("number", False, "up and down: the damping", KD),
        "kp_fwd": ("number", False, "the distance (forward and back): the gain", KP),
        "kd_fwd": ("number", False, "the distance: the damping", KD),
        "filter": ("number", False, "smoothing of where the target is in the frame: less is smoother and slower", FILTER),
        "filter_fwd": ("number", False, "smoothing of the target's size in the frame (the distance): less is smoother "
                                        "and slower", FILTER)}),
    "set_target_speed": ("Set the target's speed", "now", {
        "speed": ("number", True, "metres per second", ("speed_min", "speed_max", "m/s"))}),
    "target": ("Steer the target by hand (the red player's own: never the agent's)", "now", {
        "turn": ("number", False, "degrees added to its course, right is plus"),
        "course": ("number", False, "its course, deg clockwise from north (instead of turn)"),
        "faster": ("number", False, "m/s added to its speed, minus slows it"),
        "speed": ("number", False, "its speed along its course, m/s; minus is backwards (instead of faster)"),
        "side": ("number", False, "its speed across its course, m/s: plus to its right, minus to its left, 0 none")}),
    "reset_target": ("Put the target back at its start", "now", {
        "circuit": ("target_circuit", False, "the path it then flies (default: the one it has)")}),
    "camera_pitch": ("Tilt the camera", "now", {
        "pitch": ("number", True, "degrees: minus looks at the ground, plus at the sky",
                  ("camera_pitch_min_deg", "camera_pitch_max_deg", "deg"))}),
    "add_place": ("Name a place, or move the one of that name", "set", {
        "name": ("text", True, "its name"), "east": ("number", True, "metres east of the start point"),
        "north": ("number", True, "metres north of the start point")}),
    "rename_place": ("Rename a place", "set", {"name": ("text", True, "its name now"), "to": ("text", True, "its new name")}),
    "remove_place": ("Remove a place", "set", {"name": ("text", True, "its name")}),
    "when": ("Set a rule the console watches while the drone is in the air: when the condition comes true the steps "
             "are flown, through the rules as any command, in place of what is flown then", "set", {
        "condition": ("condition", True, "target_nearer / target_farther: than metres; target_lost: the camera has not "
                                         "seen it for seconds; target_seen; far_from_home: the drone, than metres"),
        "metres": ("number", False, "for target_nearer, target_farther, far_from_home", (1.0, 1000.0, "m")),
        "seconds": ("number", False, f"for target_lost (default {LOST_S:g})", (1.0, 60.0, "s")),
        "steps": ("rule_steps", True, "what is flown then, each {name, params}: hold alone, or one or several of " +
                                      ", ".join(PLAN_STEPS)),
        "again": ("bool", False, "true: the rule stays and fires each time the condition comes true anew (default: "
                                 "it fires once and is removed)")}),
    "remove_rule": ("Remove a rule, or all of them", "set", {
        "rule": ("integer", False, "its number (default: all the rules)")}),
}
THEN = ("bool", False, "true: start when what is flown now is finished, instead of replacing it (steps in a row)")
NEEDS_AIR = ("find_target", "follow", "run_laps", "fly_circuit", "go_to", "move")   # these take off by themselves from the ground
READS = {"read_state": "Read the state: the drone, the target, what is flown and what waits, the rules, limits, the "
                       "last minute's events",
         "read_laps": "Read the laps of following flown in this session, measured by the console: how each ended, "
                      "its seconds, the distance kept, the target in the frame, and the follow settings it was flown with"}
DOING = {"takeoff": "taking off", "find_target": "looking for the target", "follow": "following the target",
         "run_laps": "following the target, by laps",
         "fly_circuit": "flying a figure", "go_to": "flying to a point", "move": "moving",
         "create_plan": "flying a plan", "return_home": "returning home", "land": "landing",
         "end_session": "landing to end the session"}


def bounds(spec, limits):
    """(least, most, unit) of a parameter as its catalog entry bounds it, or None: it has no bounds of its own."""
    if len(spec) < 4:
        return None
    least, most, unit = spec[3]
    return (limits[least] if isinstance(least, str) else least), (limits[most] if isinstance(most, str) else most), unit


def catalog(limits=None):
    """The commands and the reads as data: what the page draws and the agent is given as tools. With the limits, a
    bounded parameter carries its min, max and unit."""
    out = []
    for name, (title, kind, params) in COMMANDS.items():
        params = dict(params, then=THEN) if kind == "flight" else params
        entry = {"name": name, "title": title, "kind": kind, "player": name in PLAYER, "params": []}
        for key, spec in params.items():
            param = {"name": key, "kind": spec[0], "required": spec[1], "help": spec[2]}
            if limits is not None and bounds(spec, limits):
                param["min"], param["max"], param["unit"] = bounds(spec, limits)
            entry["params"].append(param)
        out.append(entry)
    return out + [{"name": name, "title": title, "kind": "read", "params": []} for name, title in READS.items()]


def load_config(path=CONFIG):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def nearest_on_path(a, b, p):
    """Level metres from the point p to the nearest point of the straight flight a -> b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dy * dy
    k = 0.0 if length < 1e-9 else min(1.0, max(0.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length))
    return math.hypot(a[0] + k * dx - p[0], a[1] + k * dy - p[1])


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


# the console's HTTP entries: path -> (method, what it is for). install() serves them; the architecture page
# (console_architecture.py) lists them
API = {"/console": ("GET", "the page"),
       "/api/console": ("GET", "what the page polls: the state, the journal's new lines, the agent's status"),
       "/api/console/setup": ("GET", "what does not change during a run: the catalog, the limits, the engine"),
       "/api/console/read": ("GET", "read_state, word for word what the agent is given"),
       "/api/console/laps": ("GET", "read_laps, word for word what the agent is given"),
       "/api/console/mission": ("GET", "each line of the operator and what came of it, as cards"),
       "/api/console/check": ("POST", "what a command would do: the rules' verdict, nothing changes"),
       "/api/console/command": ("POST", "a command of the catalog: the entry of the buttons, a terminal and the agent alike"),
       "/api/console/chat": ("POST", "a typed or spoken line for the agent"),
       "/api/console/new_session": ("POST", "a new session on a chosen engine (console_demo.py only)")}


class Refused(Exception):
    """A rule said no: why, and the parameters that would be allowed, if there are such."""

    def __init__(self, reason, instead=None):
        super().__init__(reason)
        self.reason, self.instead = reason, instead


class Console:
    def __init__(self, parent, cfg=None, clock=time.time, places_file=None):
        self.parent = parent                  # the Experimentor: its planners and managers fly the commands
        self.cfg = cfg or load_config()
        self.limits, self.clock = self.cfg["limits"], clock
        height = self.cfg["defaults"].get("target_height_m")      # the target's height in a console session: above the map's roofs
        if height is not None:
            parent.config.SITL_target_Z = float(height)
        self.places_file = places_file        # where the places are kept between runs (None: this run only)
        places = self.cfg.get("places", [])
        if places_file and Path(places_file).is_file():
            try:
                places = json.loads(Path(places_file).read_text(encoding="utf-8"))
            except (OSError, ValueError):
                pass                          # an unreadable file: the config's places
        self.places = {p["name"]: [float(p["east"]), float(p["north"])] for p in places}
        self.fell_short = None                # why the flight being flown ended short of its goal (the target lost)
        self.count = 0                        # commands and the agent's turns, numbered in the order they came
        self.lock = threading.RLock()
        self.t0 = clock()
        self.live = False                     # True while Console.run() leads the flight (the --mission console run)
        self.airborne = False
        self.records, self.journal = [], []
        self.queue, self.now, self.current = [], [], None      # flights waiting, now commands waiting, the flight flown
        self.why_interrupted = None           # stopped / replaced: what the interrupted flight's record will say
        self.steer = None                     # the target steered by hand: {"course", "speed", "side"}; None: it flies its circuit
        self.steer_sent = None                # the velocity last given to it, (east, north) m/s
        self.target_track = []                # (seconds, position) of the target's last second: its course is read off it
        self.track = []                       # (seconds, position) of the last second: the speed is read off it
        self.on_stop = None                   # called when hold is accepted (the agent drops its unsent commands)
        self.rules, self.rules_made = [], 0   # the rules watched (when), and how many were ever set: a rule's number
        self.seen_at = None                   # when the camera last saw the target, by the clock
        self.laps, self.laps_flown, self.lap = [], 0, None     # the laps measured, how many, the one being flown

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

    def order(self):
        """The next number of the order things came in: a command's record, a turn of the agent."""
        with self.lock:
            self.count += 1
            return self.count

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
            unit = f" {unit}" if unit else ""
            raise Refused(f"{key} {params[key]:g}{unit} is outside {low:g} to {high:g}{unit}",
                          instead=dict(params, **{key: allowed}))

    def _params(self, name, params, plan_step=False):
        """A command's parameters, typed and inside the limits, or Refused. Nothing of the drone's state is read."""
        if name not in COMMANDS:
            raise Refused(f"there is no command {name}: the catalog has {', '.join(COMMANDS)}")
        title, kind, spec = COMMANDS[name]
        spec = dict(spec, then=THEN) if kind == "flight" and not plan_step else spec
        if not isinstance(params, dict):
            raise Refused("params must be an object")
        unknown = [key for key in params if key not in spec]
        if unknown:
            raise Refused(f"{name} takes no {', '.join(unknown)}" + (f": it takes {', '.join(spec)}" if spec else ""))
        out = {}
        for key, (ptype, required, *_) in spec.items():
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
            elif ptype in ("text", "place"):
                if not isinstance(params[key], str) or not 1 <= len(params[key].strip()) <= 24:
                    raise Refused(f"{key} is a name of 1 to 24 characters")
                out[key] = params[key].strip()
            elif ptype in ("steps", "rule_steps"):
                out[key] = params[key]                    # checked whole: _steps (with the drone's state), _rule
            else:
                allowed = {"circuit": CIRCUITS, "target_circuit": TARGET_CIRCUITS, "direction": DIRECTIONS,
                           "condition": tuple(CONDITIONS)}[ptype]
                if params[key] not in allowed:
                    raise Refused(f"{key} is one of {', '.join(allowed)}")
                out[key] = params[key]
        if name == "fly_circuit":
            out.setdefault("radius", self.cfg["defaults"]["circuit_radius_m"])
            out.setdefault("laps", self.cfg["defaults"]["circuit_laps"])
        for key, entry in spec.items():                   # the bounds the catalog declares
            if key in out and bounds(entry, self.limits):
                self._within(out, key, *bounds(entry, self.limits))
        return out

    def _ghost(self, then=None):
        """The drone as it will be when a new flight starts: after what waits (then) or after what it replaces.
        known: its place then is its place now (nothing is flown before it)."""
        before = ([self.current] if self.current else []) + self.queue if then else \
                 [self.current] if self.current and self.current["name"] in ("takeoff", "land", "end_session") else []
        airborne, ending = self.airborne, False
        for record in before:
            if "ends_airborne" in record:                  # a plan: as its last step leaves the drone
                airborne = record["ends_airborne"]
            elif record["name"] in ("takeoff",) + NEEDS_AIR:
                airborne = True
            elif record["name"] in ("land", "end_session"):
                airborne = False
            ending = ending or record["name"] == "end_session"
        position, yaws = getattr(self.parent, "position", None), getattr(self.parent, "yaws", None)
        return {"airborne": airborne, "ending": ending,
                "pos": [float(v) for v in position[:3]] if position is not None else [0.0, 0.0, 0.0],
                "heading": (90.0 - math.degrees(yaws[-1])) % 360 if yaws else 0.0,
                "known": position is not None and not (then and any(r["name"] != "takeoff" for r in before))}

    @staticmethod
    def _air(name, ghost, later=False):
        """What cannot be flown from the ground, or from the air."""
        if name == "takeoff" and ghost["airborne"]:
            raise Refused("the drone is in the air by then" if later else "the drone is already in the air")
        if name in ("land", "return_home") and not ghost["airborne"]:
            raise Refused("the drone is on the ground by then" if later else "the drone is on the ground")

    def _place_point(self, name):
        """(the place's name as it is kept, [east, north])."""
        if name.lower() == HOME:
            return HOME, [0.0, 0.0]
        found = [n for n in self.places if n == name] or [n for n in self.places if n.lower() == name.lower()]
        if len(found) != 1:
            raise Refused(f"there is no place {name}: the places are {', '.join([HOME] + list(self.places))}")
        return found[0], self.places[found[0]]

    def _target_gap(self, pos):
        """Level metres from a point to the target, and the least the drone keeps; (None, least) with no target."""
        target = getattr(self.parent, "target_current", None)
        least = float(getattr(self.parent.config, "follow_min_distance_m", 15.0))
        return (None if target is None else math.hypot(pos[0] - target[0], pos[1] - target[1])), least

    def _aim(self, name, params, ghost):
        """Where a go_to or a move ends, from the drone as the ghost has it: {point, text, metres}, or Refused.
        point is None when it can only be told when the flight starts (a move after a flight that ends anywhere)."""
        lim, pos, known = self.limits, ghost["pos"], ghost["known"]
        level = pos[2] if ghost["airborne"] else self.cfg["defaults"]["takeoff_height_m"]      # it takes off first
        if name == "go_to":
            beside = [key for key in ("bearing", "distance") if key in params]
            if "place" in params:
                if "east" in params or "north" in params or len(beside) == 1:
                    raise Refused("go_to takes a place alone, a place with both bearing and distance, or east and north")
                place, spot = self._place_point(params["place"])
                east, north, where = spot[0], spot[1], f"to {place}"
                if beside:
                    rad = math.radians(params["bearing"])
                    east, north = east + params["distance"] * math.sin(rad), north + params["distance"] * math.cos(rad)
                    where = f"to {params['distance']:g} m from {place}, bearing {params['bearing'] % 360:.0f} deg"
            elif "east" in params and "north" in params and not beside:
                east, north = params["east"], params["north"]
                where = f"to {east:.0f} m east, {north:.0f} m north"
            else:
                raise Refused("go_to needs a place, or both east and north")
            point = [east, north, params.get("height", level)]
            text = f"flies {where}" + (f", {params['height']:g} m up" if "height" in params else "")
        else:
            direction, far = params["direction"], params["distance"]
            if not known:                                  # by the nose and the place of the moment it starts
                return {"point": None, "metres": far, "text": f"moves {far:g} m {direction} from where it then is"}
            if direction in ("up", "down"):
                point = [pos[0], pos[1], level + (far if direction == "up" else -far)]
                if not lim["height_min_m"] <= point[2] <= lim["height_max_m"]:
                    raise Refused(f"that is {point[2]:.0f} m up: the heights are {lim['height_min_m']:g} to "
                                  f"{lim['height_max_m']:g} m")
                text = f"goes {direction} {far:g} m, to {point[2]:.0f} m up"
            else:
                course = COMPASS[direction] if direction in COMPASS else (ghost["heading"] + BODY[direction]) % 360
                rad = math.radians(course)
                point = [pos[0] + far * math.sin(rad), pos[1] + far * math.cos(rad), level]
                text = f"moves {far:g} m {direction}, course {course:.0f} deg"
        out = math.hypot(point[0], point[1])
        if out > lim["area_radius_m"]:
            edge = name == "go_to" and "east" in params and dict(
                params, east=round(point[0] / out * lim["area_radius_m"], 1), north=round(point[1] / out * lim["area_radius_m"], 1))
            raise Refused(f"that is {out:.0f} m from the start point: the area ends at {lim['area_radius_m']:g} m",
                          instead=edge or None)
        self._clear_of_target(pos if known else None, point)
        return {"point": point, "text": text,
                "metres": round(math.dist(pos, point), 1) if known else None}

    def _clear_of_target(self, start, aim):
        """Refuse a flight that passes nearer to the target (where it is now) than the follow's minimum distance,
        unless it only leaves. The drone never flies up to the target: this is the same rule for a flight to a point."""
        target = getattr(self.parent, "target_current", None)
        if target is None:
            return
        gap, least = self._target_gap(aim)
        near = gap if start is None else nearest_on_path(start, aim, target)
        if near < least - 1e-6 and (start is None or near < self._target_gap(start)[0] - 1e-6):
            raise Refused(f"that passes {near:.0f} m from the target: the drone keeps {least:g} m from it")

    def _steps(self, steps, ghost):
        """A whole plan checked before it starts: each step by the same rules, from where the one before it leaves the
        drone. The steps to fly (a repeat written out), and whether the drone is in the air at the end."""
        if not isinstance(steps, list) or not steps:
            raise Refused(f"a plan has 1 to {PLAN_MAX} steps")
        written, flat = 0, []                              # a repeat written out: its steps, times over, each with its lap
        for step in steps:
            if isinstance(step, dict) and step.get("name") == "repeat":
                inner, times = (step.get("params") or {}).get("steps"), (step.get("params") or {}).get("times")
                if not isinstance(inner, list) or not inner or not isinstance(times, int) or isinstance(times, bool) \
                        or not 2 <= times <= REPEAT_MAX or any(isinstance(s, dict) and s.get("name") == "repeat" for s in inner):
                    raise Refused(f"repeat takes {{times, steps}}: times a whole number from 2 to {REPEAT_MAX}, steps "
                                  "the commands to fly that many times (no repeat inside a repeat)")
                written += len(inner)
                flat += [(s, [lap + 1, times]) for lap in range(times) for s in inner]
            else:
                written += 1
                flat.append((step, None))
        if written > PLAN_MAX:
            raise Refused(f"a plan has 1 to {PLAN_MAX} steps as written (a repeat's own steps counted once)")
        if len(flat) > PLAN_FLOWN:
            raise Refused(f"that is {len(flat)} steps to fly: a plan flies at most {PLAN_FLOWN}")
        ghost, out = dict(ghost, pos=list(ghost["pos"])), []
        for i, (step, lap) in enumerate(flat):
            try:
                if not isinstance(step, dict) or step.get("name") not in PLAN_STEPS:
                    raise Refused(f"a step is {{name, params}}, its name one of {', '.join(PLAN_STEPS)}, or repeat")
                name = step["name"]
                params = self._params(name, step.get("params") or {}, plan_step=True)
                self._air(name, ghost, later=True)
                text, says, fly, metres = self._words(name, params), None, None, None
                takeoff = self.cfg["defaults"]["takeoff_height_m"]
                if name in ("go_to", "move"):
                    aim = self._aim(name, params, ghost)
                    text, says, metres = f"{text}: {aim['text']}", aim["text"], aim["metres"]
                    if aim["point"] is None:
                        ghost["known"] = False
                    else:
                        if name == "move" and params["direction"] not in ("up", "down"):
                            # forward / right are by the nose as it is when the plan is checked: the point is kept,
                            # however the nose turns on the way (a square is forward, right, back, left)
                            fly = {"name": "go_to", "params": {"east": round(aim["point"][0], 1) + 0.0,
                                                               "north": round(aim["point"][1], 1) + 0.0}}
                        ghost["pos"] = list(aim["point"])
                elif name in ("fly_circuit", "find_target", "follow", "run_laps"):
                    ghost["known"] = False                 # where and how they end is not known beforehand
                elif name == "return_home":
                    ghost["pos"][:2] = [0.0, 0.0]
                if name == "land":
                    ghost["airborne"], ghost["pos"][2] = False, 0.0
                elif not ghost["airborne"]:
                    ghost["airborne"], ghost["pos"][2] = True, max(ghost["pos"][2], takeoff)
            except Refused as refusal:
                raise Refused(f"step {i + 1}" + (f" (lap {lap[0]} of {lap[1]})" if lap else "") + f": {refusal.reason}")
            out.append({"n": i + 1, "name": name, "params": params, "text": text, "says": says, "fly": fly, "metres": metres,
                        "lap": lap, "state": "waiting", "t": None, "t_end": None, "note": None})
        return out, ghost["airborne"]

    def _verdict(self, name, params):
        """(the checked parameters of a command, what the rules computed for it), or Refused. Nothing changes."""
        out, more = self._params(name, params), {}
        kind = COMMANDS[name][1]
        if name in ("set_target_speed", "reset_target") and getattr(self.parent, "Controller_Target", None) is None:
            raise Refused("this run has no simulated target to command")
        if name == "find_target" and getattr(self.parent, "target_current", None) is None:
            raise Refused("this run has no target to find")
        if name == "set_follow":
            more["says"] = self._follow_set(out, apply=False)
        if kind == "set":
            more["says"] = self._set(name, out, apply=False)
        if kind == "flight":
            if not self.live:
                raise Refused("this run flies its own fixed mission: start it with --mission console to command flights "
                              "(hold, the speeds, the camera, the target and the places work in any run)")
            if getattr(self.parent, "should_be_closed", False):
                raise Refused("the session is ending")
            ghost = self._ghost(out.get("then"))
            if name == "takeoff" and ghost["airborne"] and not self.airborne:
                raise Refused("a takeoff is already ordered")
            self._air(name, ghost)
            if ghost["ending"] and out.get("then"):
                raise Refused("the session ends before this would start")
            if out.get("then") and len(self.queue) >= self.limits["queue_max"]:
                raise Refused(f"at most {self.limits['queue_max']} flights wait in a row")
            if name in ("go_to", "move"):
                aim = self._aim(name, out, ghost)
                more.update(says=aim["text"], metres=aim["metres"])
            if name == "create_plan":
                more["plan"], more["ends_airborne"] = self._steps(out["steps"], ghost)
                more["says"] = "; ".join(f"{s['n']}) {s['text']}" for s in more["plan"])
        return out, more

    def check(self, name, params):
        """What a command would do; nothing changes."""
        with self.lock:
            try:
                out, more = self._verdict(name, params or {})
                return {"ok": True, "params": out, "text": self._words(name, out), "says": more.get("says"),
                        "steps": [s["text"] for s in more.get("plan", [])]}
            except Refused as refusal:
                return {"ok": False, "text": refusal.reason, "instead": refusal.instead}

    @staticmethod
    def _words(name, params):
        def value(k, v):
            return f"{len(v)} steps" if k == "steps" and isinstance(v, list) else \
                f"{k}={v:g}" if isinstance(v, float) else f"{k}={v}"
        inner = ", ".join(value(k, v) for k, v in params.items() if k != "then")
        return f"{name}({inner})" + (" after what is flown" if params.get("then") else "")

    def _place(self, command, params, apply):
        """Name a place or move it, rename it, remove it. A flight on its way keeps the point it was sent to."""
        name, places = params["name"], dict(self.places)
        if name.lower() == HOME or params.get("to", "").lower() == HOME:
            raise Refused(f"{HOME} is the start point: it is not named anew, moved or removed")
        if command == "add_place":
            if math.hypot(params["east"], params["north"]) > self.limits["area_radius_m"]:
                raise Refused(f"that is outside the area ({self.limits['area_radius_m']:g} m from the start point)")
            if name not in places and len(places) >= self.limits["places_max"]:
                raise Refused(f"at most {self.limits['places_max']} places are kept")
            text = f"Place {name}: {params['east']:.0f} m east, {params['north']:.0f} m north" + (", moved" if name in places else "")
            places[name] = [round(params["east"], 1), round(params["north"], 1)]
        elif name not in places:
            raise Refused(f"there is no place {name}: the places are {', '.join(places) or 'none'}")
        elif command == "rename_place":
            if params["to"] != name and params["to"] in places:
                raise Refused(f"there is a place {params['to']} already")
            places = {(params["to"] if n == name else n): p for n, p in places.items()}      # it keeps its turn
            text = f"Place {name} is now {params['to']}"
        else:
            del places[name]
            text = f"Place {name} is removed"
        if apply:
            self.places = places
            if self.places_file:
                try:
                    Path(self.places_file).write_text(json.dumps(self._places_list(), ensure_ascii=False, indent=1) + "\n",
                                                      encoding="utf-8")
                except OSError:
                    pass                      # the places stay for this run
        return text

    def _places_list(self):
        return [{"name": n, "east": p[0], "north": p[1]} for n, p in self.places.items()]

    def _set(self, command, params, apply, author="operator"):
        """A command of the console's own data: the places, the rules. What it says; with apply it is done."""
        if command == "when":
            return self._rule(params, apply, author)
        if command == "remove_rule":
            return self._rule_remove(params, apply)
        return self._place(command, params, apply)

    # ------------------------------------------------------------------------------------------------ the rules (when)
    def _rule(self, params, apply, author):
        """A rule: its condition and its steps, typed and inside the limits. Whether the steps can be flown is told
        when the rule fires, from where the drone then is: they go through the rules as any command."""
        if not self.live:
            raise Refused("this run flies its own fixed mission: a rule would have nothing to fly")
        condition, (needs, words) = params["condition"], CONDITIONS[params["condition"]]
        for key in ("metres", "seconds"):
            if key in params and key != needs:
                raise Refused(f"{condition} takes no {key}")
        if needs == "metres" and "metres" not in params:
            raise Refused(f"{condition} needs metres")
        steps = params["steps"]
        if not isinstance(steps, list) or not 1 <= len(steps) <= PLAN_MAX:
            raise Refused(f"a rule flies 1 to {PLAN_MAX} steps")
        checked = []
        for i, step in enumerate(steps):
            name = step.get("name") if isinstance(step, dict) else None
            if name == "hold" and len(steps) == 1:
                checked.append({"name": "hold", "params": {}})
                continue
            if name not in PLAN_STEPS:
                raise Refused(f"step {i + 1}: a rule's step is {{name, params}}, its name one of "
                              f"{', '.join(PLAN_STEPS)}, or hold alone")
            try:
                checked.append({"name": name, "params": self._params(name, step.get("params") or {}, plan_step=True)})
            except Refused as refusal:
                raise Refused(f"step {i + 1}: {refusal.reason}")
        if len(self.rules) >= self.limits["rules_max"]:
            raise Refused(f"at most {self.limits['rules_max']} rules are watched: remove one first")
        measure = {"metres": params.get("metres"), "seconds": params.get("seconds", LOST_S)}
        text = f"when {words.format(**measure)}: " + ", ".join(self._words(s["name"], s["params"]) for s in checked) + \
               (" (each time)" if params.get("again") else "")
        rule = dict(measure, id=self.rules_made + 1, condition=condition, steps=checked, text=text,
                    again=bool(params.get("again")), fired=0, was=False, since=self.clock(), author=author)
        # true already, in the air: it fires at the next frame, and whoever set it is told so here
        at_once = "; the condition holds already: it fires at once" if self.airborne and self._rule_true(rule, self.clock())[0] else ""
        if not apply:
            return text + at_once
        self.rules_made += 1
        self.rules.append(rule)
        return f"Rule {rule['id']}: {text}{at_once}"

    def _rule_remove(self, params, apply):
        if not self.rules:
            raise Refused("there are no rules")
        gone = [r for r in self.rules if "rule" not in params or r["id"] == params["rule"]]
        if not gone:
            raise Refused(f"there is no rule {params['rule']}: the rules are {', '.join(str(r['id']) for r in self.rules)}")
        if apply:
            self.rules = [r for r in self.rules if r not in gone]
        return "Removed: " + "; ".join(f"rule {r['id']} ({r['text']})" for r in gone)

    def _rule_true(self, rule, now):
        """(whether the rule's condition holds now, how it is said), from what read_state knows."""
        P = self.parent
        position, target = getattr(P, "position", None), getattr(P, "target_current", None)
        condition = rule["condition"]
        if condition == "far_from_home":
            far = None if position is None else math.hypot(position[0], position[1])
            return far is not None and far > rule["metres"], \
                f"the drone is {far or 0:.0f} m from home, farther than {rule['metres']:g} m"
        if target is None:
            return False, None
        if condition in ("target_nearer", "target_farther"):
            if position is None:
                return False, None
            gap = math.dist([float(v) for v in target[:3]], [float(v) for v in position[:3]])
            nearer = condition == "target_nearer"
            return (gap < rule["metres"] if nearer else gap > rule["metres"]), \
                f"the target is {gap:.0f} m away, {'nearer' if nearer else 'farther'} than {rule['metres']:g} m"
        if condition == "target_seen":
            return getattr(P, "ROI", None) is not None, "the camera sees the target"
        unseen = now - max(rule["since"], self.seen_at or rule["since"])       # target_lost: counted from the rule's start
        return unseen > rule["seconds"], f"the camera has not seen the target for {unseen:.0f} s"

    def _watch(self, now):
        """Every frame: a rule whose condition has come true fires. Its steps are a command of the console itself:
        one step is that command, several are a plan; the rules check it as any other."""
        fire = []
        with self.lock:
            if getattr(self.parent, "ROI", None) is not None:
                self.seen_at = now
            landing = self.current and self.current["name"] in ("takeoff", "land", "end_session")
            if not self.rules or not self.live or not self.airborne or landing or \
                    getattr(self.parent, "should_be_closed", False):
                return
            for rule in list(self.rules):
                true, how = self._rule_true(rule, now)
                if true and not rule["was"]:
                    rule["fired"] += 1
                    if not rule["again"] or rule["fired"] >= self.limits["rule_fires_max"]:
                        self.rules.remove(rule)
                    fire.append((rule, how, rule not in self.rules))
                rule["was"] = true
        for rule, how, gone in fire:
            steps = rule["steps"]
            name, params = (steps[0]["name"], steps[0]["params"]) if len(steps) == 1 else ("create_plan", {"steps": steps})
            self.note("system", "rule", f"Rule {rule['id']} fires: {how}" +
                      ("" if not gone else "; the rule is removed" if not rule["again"] else
                       f"; the rule is removed after {rule['fired']} times"))
            record = self.command(name, params, "system")
            with self.lock:
                self.records[record["id"]]["by_rule"] = f"rule {rule['id']}: {rule['text']}"

    # ------------------------------------------------------------------------------------------------ the follow settings
    def _follow_now(self):
        """How the target is followed now: the distances, the hold time, the gains (None: no follow controller)."""
        P, config = self.parent, self.parent.config
        pid = getattr(P, "pid_params", None)
        return {"distance_m": getattr(config, "follow_distance_m", None),
                "min_distance_m": getattr(config, "follow_min_distance_m", None),
                "max_distance_m": getattr(config, "follow_max_distance_m", None),
                "hold_s": getattr(config, "follow_hold_s", None),
                "gains": pid and {key: round(float(getattr(pid, attr)), 3) for key, attr in GAINS.items()}}

    def _follow_set(self, params, apply):
        """set_follow: only what is named changes. The minimum distance is not among it: the drone never flies up
        to the target, whoever asks."""
        P, config = self.parent, self.parent.config
        if not params:
            raise Refused("say what changes: " + ", ".join(COMMANDS["set_follow"][2]))
        if "distance" in params:
            least = float(getattr(config, "follow_min_distance_m", 15.0))
            most = float(getattr(config, "follow_max_distance_m", 60.0))
            if not least < params["distance"] < most:
                raise Refused(f"the follow distance lies between the minimum {least:g} m and the maximum {most:g} m")
        gains = [key for key in GAINS if key in params]
        pid = getattr(P, "pid_params", None)
        if gains and pid is None:
            raise Refused("this engine flies point masses: it has no follow controller to tune (native and PX4 have); "
                          "distance and hold_seconds work here",
                          instead={k: v for k, v in params.items() if k not in GAINS} or None)
        if apply:
            if "distance" in params:
                config.follow_distance_m = params["distance"]
            if "hold_seconds" in params:
                config.follow_hold_s = params["hold_seconds"]
            for key in gains:
                setattr(pid, GAINS[key], params[key])
            P.MissionPlanner2D.update_config(config)
            P.MissionPlanner2D.PID.update_config(config)       # the distance is a size in the frame there
        return "the follow: " + ", ".join(f"{key} {value:g}" for key, value in params.items())

    # ------------------------------------------------------------------------------------------------ the laps
    def _lap_sample(self, now):
        """Every frame of a follow: the lap being flown is measured, from what the console reads anyway."""
        P = self.parent
        planner, position = getattr(P, "MissionPlanner2D", None), getattr(P, "position", None)
        target = getattr(P, "target_current", None)
        if planner is None or planner.mode is None or not getattr(P, "do_follow_me", False) or position is None or target is None:
            return
        with self.lock:
            lap = self.lap
            if lap is None:
                lap = self.lap = {"t": self.seconds(), "t0": now, "now": now, "command": self.current and self.current["id"],
                                  "lap": getattr(planner.PID, "current_lap_id", None) or None,
                                  "with": dict(self._follow_now(), speed_max=round(float(P.config.v_max), 1)),
                                  "frames": 0, "seen": 0, "sum": 0.0, "min": math.inf, "max": 0.0, "reached": None,
                                  "off": 0.0, "near": 0, "near_min": math.inf, "near_max": 0.0,
                                  "hor": 0.0, "ver": 0.0, "centred": 0}
            gap = math.dist([float(v) for v in target[:3]], [float(v) for v in position[:3]])
            seen = getattr(P, "ROI", None) is not None
            lap.update(now=now, frames=lap["frames"] + 1, seen=lap["seen"] + seen, sum=lap["sum"] + gap,
                       min=min(lap["min"], gap), max=max(lap["max"], gap))
            aim = lap["with"]["distance_m"]
            if aim:
                if lap["reached"] is None and gap <= aim * REACHED:
                    lap["reached"] = now - lap["t0"]
                if lap["reached"] is not None:        # since it came to the follow distance: how well it is kept
                    lap.update(off=lap["off"] + abs(gap - aim), near=lap["near"] + 1,
                               near_min=min(lap["near_min"], gap), near_max=max(lap["near_max"], gap))
            pid = getattr(P, "pid_params", None)
            if pid is not None and seen and planner.mode == "follow_target_air":      # where the target is in the frame
                lap.update(hor=lap["hor"] + abs(float(pid.error_hor_filtered)),
                           ver=lap["ver"] + abs(float(pid.error_ver_filtered)), centred=lap["centred"] + 1)

    def lap_end(self):
        """A lap of following has ended (the experiment's fly_laps says so, while the planner still holds how): what
        was measured becomes a lap of read_laps."""
        P = self.parent
        planner = getattr(P, "MissionPlanner2D", None)
        with self.lock:
            lap, self.lap = self.lap, None
            if lap is None or not lap["frames"]:
                return None
            result = "held" if planner.party else "too close" if getattr(planner, "too_close", False) else \
                "lost" if planner.mission_failed else "stopped"
            self.laps_flown += 1
            near = lap["near"]
            pid = getattr(P, "pid_params", None)
            out = {"n": self.laps_flown, "t": lap["t"], "command": lap["command"], "lap": lap["lap"], "result": result,
                   "seconds": round(lap["now"] - lap["t0"], 1),
                   "seconds_to_distance": None if lap["reached"] is None else round(lap["reached"], 1),
                   "distance_m": {"mean": round(lap["sum"] / lap["frames"], 1), "min": round(lap["min"], 1),
                                  "max": round(lap["max"], 1)},
                   # once at the follow distance: the mean metres off it, and how far apart its nearest and farthest were
                   "kept": {"off_m": round(lap["off"] / near, 1),
                            "swing_m": round(lap["near_max"] - lap["near_min"], 1)} if near else None,
                   "in_view_pct": round(100.0 * lap["seen"] / lap["frames"]),
                   # the target's mean offset from the middle of the frame, percent of its width and of its height
                   "frame_off_pct": {"hor": round(100.0 * lap["hor"] / lap["centred"], 1),
                                     "ver": round(100.0 * lap["ver"] / lap["centred"], 1)} if lap["centred"] else None,
                   "flown_with": lap["with"],
                   "gains_at_end": pid and {key: round(float(getattr(pid, attr)), 3) for key, attr in GAINS.items()}}
            self.laps = (self.laps + [out])[-LAPS_KEPT:]
        aim = lap["with"]["distance_m"]
        kept = f"{out['kept']['off_m']:g} m off the {aim:g} m once there" if out["kept"] else             f"nearest {out['distance_m']['min']:g} m, it did not come to the {aim:g} m"
        self.note("system", "flight", f"Lap {out['n']}: {result} in {out['seconds']:g} s, {kept}, the target in the "
                                      f"frame {out['in_view_pct']}% of it", command=lap["command"])
        return out

    def read_laps(self):
        """The laps of following flown in this session and how the target is followed now: the console's own
        measure, the same on every engine. Nothing is left for the reader to compute but the comparison."""
        with self.lock:
            now, held = self._follow_now(), sum(1 for lap in self.laps if lap["result"] == "held")
            if now["gains"] is None:
                now["gains_note"] = "this engine flies point masses: it has no follow controller, so no gains"
            return {"schema_version": 1, "seconds": self.seconds(), "follow_now": now, "laps_flown": self.laps_flown,
                    "held": f"{held} of {len(self.laps)}" if self.laps else None,
                    "flying": self.lap is not None, "laps": self.laps[-LAPS_READ:]}

    # ------------------------------------------------------------------------------------------------ taking a command
    def command(self, name, params=None, author="operator"):
        """Check, then accept: the record of the command (refused: with the reason). Any thread may call it."""
        params = params or {}
        if author not in AUTHORS:
            author = "cli"
        if name in PLAYER:                    # a hand on the target: done here, no record (a held key sends ten a second)
            with self.lock:
                try:
                    if author == "agent":
                        raise Refused("the target is the red player's: a person steers it, not the agent")
                    return {"name": name, "state": "done", "text": self._steer(self._params(name, params)), "instead": None}
                except Refused as refusal:
                    return {"name": name, "state": "refused", "text": refusal.reason, "instead": refusal.instead}
        with self.lock:
            record = {"id": len(self.records), "order": self.order(), "t": self.seconds(), "t_end": None,
                      "name": name, "params": params,
                      "author": author, "state": "waiting",
                      "text": self._words(name, params if isinstance(params, dict) else {}),
                      "instead": None, "result": None}
            self.records.append(record)
            try:
                record["params"], more = self._verdict(name, params)
                params = record["params"]
            except Refused as refusal:
                record.update(state="refused", text=refusal.reason, instead=refusal.instead, t_end=record["t"])
                self.note(author, "refused", f"{name}: {refusal.reason}", command=record["id"])
                return self._brief(record)
            record.update(more, text=self._words(name, params))
            if "plan" in record:                          # the steps it flies: a repeat written out
                record["text"] = self._words(name, dict(params, steps=record["plan"]))
            said = record["text"] + (f": {record['says']}" if record.get("says") else "")
            if COMMANDS[name][1] == "set":                # the console's own data: done here, at once
                record.update(state="done", t_end=record["t"], result=self._set(name, params, apply=True, author=author))
                self.note(author, "command", record["result"], command=record["id"])
            elif name == "hold":
                gone = 0 if author == "system" else len(self.rules)     # a rule's own hold leaves the other rules
                if gone:
                    self.rules = []
                self._drop_queue("stopped")
                landing = self.current and self.current["name"] in ("takeoff", "land", "end_session")
                if self.current and not landing:
                    self._interrupt("stopped")
                self.now.append(record)
                self.note(author, "command", "Hold: the queue is emptied" +
                          (f", {gone} rule{'s' * (gone > 1)} removed" if gone else "") +
                          (f"; the {DOING[self.current['name']]} goes on, it is not interrupted" if landing else ""),
                          command=record["id"])
                if self.on_stop and author != "agent":
                    self.on_stop("STOP was pressed")
            elif COMMANDS[name][1] == "now":
                self.now.append(record)
                self.note(author, "command", said, command=record["id"])
            else:
                if not params.get("then"):
                    self._drop_queue("replaced")
                    if self.current and self.current["name"] not in ("takeoff", "land", "end_session"):
                        self._interrupt("replaced")
                self.queue.append(record)
                self.note(author, "command", said, command=record["id"])
            return self._brief(record)

    @staticmethod
    def _brief(record):
        """A record for whoever sent the command: a copy, a plan as its steps' words."""
        out = {k: v for k, v in record.items() if k != "plan"}
        if "plan" in record:
            out["steps"] = [s["text"] for s in record["plan"]]
        return out

    def _drop_queue(self, state):
        for record in self.queue:
            record.update(state=state, t_end=self.seconds())
            for step in record.get("plan", []):
                step["state"] = "not flown"
        self.queue = []

    def _interrupt(self, why):
        self.why_interrupted = why
        self.parent.interrupt = True          # the flight's own loop sees it at its next frame and returns

    # ------------------------------------------------------------------------------------------------ the mission thread
    # ------------------------------------------------------------------------------------------------ the target by hand
    def _target_course(self):
        """The way the target flies over the ground, deg clockwise from north; standing still: north."""
        if len(self.target_track) > 1:
            (_, a), (_, b) = self.target_track[0], self.target_track[-1]
            if math.hypot(b[0] - a[0], b[1] - a[1]) > 0.3:
                return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360
        return 0.0

    def _steer(self, params):
        """The red player's hand on the target: a new course and a new speed, along its course (minus is backwards) and
        across it, the two together inside the speed's limit. The first touch takes it off its circuit as it flies."""
        P = self.parent
        if getattr(P, "steer_target", None) is None or getattr(P, "target_current", None) is None:
            raise Refused("this run has no target to steer")
        for a, b in (("turn", "course"), ("faster", "speed")):
            if a in params and b in params:
                raise Refused(f"{a} or {b}, not both")
        if not params:
            raise Refused("say what changes: turn or course, faster or speed, side")
        was = self.steer or {"course": self._target_course(), "speed": float(P.Controller_Target.PID.config.v_max), "side": 0.0}
        course = float(params.get("course", was["course"] + params.get("turn", 0.0))) % 360
        speed = float(params.get("speed", was["speed"] + params.get("faster", 0.0)))
        side = float(params.get("side", was["side"]))
        both, top = math.hypot(speed, side), self.limits["speed_max"]
        if both > top:                            # the two together: the limit, the direction kept
            speed, side = speed * top / both, side * top / both
        if self.steer is None:
            self.note("operator", "command", "The target is steered by hand (Reset target: back on its circuit)")
        self.steer = {"course": course, "speed": speed, "side": side}
        self._steer_apply()
        return f"the target steers {course:03.0f} deg at {speed:g} m/s" + \
            (f", {abs(side):g} m/s to its {'right' if side > 0 else 'left'}" if side else "")

    def _steer_apply(self):
        """The steered target's velocity, east and north; at the area's edge the part outwards is lost: it slides along."""
        P, rad = self.parent, math.radians(self.steer["course"])
        east = math.sin(rad) * self.steer["speed"] + math.cos(rad) * self.steer["side"]
        north = math.cos(rad) * self.steer["speed"] - math.sin(rad) * self.steer["side"]
        x, y = float(P.target_current[0]), float(P.target_current[1])
        out = math.hypot(x, y)
        if out > self.limits["area_radius_m"]:
            outwards = (east * x + north * y) / out
            if outwards > 0:
                east, north = east - outwards * x / out, north - outwards * y / out
        sent = (round(east, 2), round(north, 2))
        if sent != self.steer_sent:
            self.steer_sent = sent
            P.steer_target(sent)

    def pump(self):
        """Every frame, by the experiment's thread (Experimentor.process_key): the now commands, and the track."""
        target = getattr(self.parent, "target_current", None)
        if target is not None:
            now = self.clock()
            self.target_track = [(t, p) for t, p in self.target_track if now - t <= 1.0] + [(now, [float(v) for v in target[:3]])]
            with self.lock:
                if self.steer is not None:
                    self._steer_apply()
        position = getattr(self.parent, "position", None)
        if position is not None:
            now = self.clock()
            self.track = [(t, p) for t, p in self.track if now - t <= 1.0] + [(now, [float(v) for v in position[:3]])]
        self._lap_sample(self.clock())
        self._watch(self.clock())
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
        flight = COMMANDS[record["name"]][1] == "flight"
        if flight:
            self.fell_short = None
        try:
            result = run()
            with self.lock:               # ended: the flight came to its own end short of its goal (the target lost)
                record["state"] = self.why_interrupted if flight and self.why_interrupted else \
                    "ended" if flight and self.fell_short else "done"
                record["result"] = self.fell_short if record["state"] == "ended" else result
        except Refused as refusal:            # a rule, from where the drone is when the flight starts
            with self.lock:
                record["state"], record["result"] = "refused", refusal.reason
        except Exception as error:            # a flight that failed is said, the console goes on
            with self.lock:
                record["state"], record["result"] = "failed", f"{type(error).__name__}: {error}"
        record["t_end"] = self.seconds()
        if flight or record["state"] == "failed":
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
        P = self.parent
        if P.MissionManager.ensure_mission_ready() is False:
            raise RuntimeError("the drone did not take off: it is not armed")
        self.airborne = True
        up = float(self.cfg["defaults"]["takeoff_height_m"])      # the flight controller's own takeoff is lower: the rest is climbed
        if not P.interrupt and up - float(P.position[2]) > float(P.config.tol_reach_dist_meters):
            P.MissionManager.fly_to_point([float(P.position[0]), float(P.position[1]), up], max_duration=30.0)

    def _followed(self):
        planner = self.parent.MissionPlanner2D
        if planner.party:
            return "the target was held at the follow distance"
        if self.parent.interrupt:
            return None
        self.fell_short = "the drone came nearer than the minimum distance" if getattr(planner, "too_close", False) \
            else "the target is lost" if planner.mission_failed else "the follow ended before the target was held"
        return self.fell_short

    def _fly_to(self, aim):
        """To a point, then hold there. It holds earlier if the target comes nearer than the follow's minimum distance
        on the way (a flight that began nearer may leave, not close in)."""
        P, point = self.parent, aim["point"]
        gap, least = self._target_gap(P.position)
        floor = least if gap is None else min(least, gap - 0.5)
        near = {}

        def too_near():
            gap_now = self._target_gap(P.position)[0]
            if gap_now is not None and gap_now < floor:
                near["m"] = gap_now
            return bool(near)

        P.MissionManager.stop_all()
        seconds = 20.0 + 2.0 * math.dist(P.position, point) / max(float(P.config.v_max), 0.2)
        P.MissionManager.fly_to_point(point, max_duration=seconds, stop=too_near)
        if P.interrupt:
            return None
        off = math.dist([float(v) for v in P.position[:3]], point)
        if near:
            self.fell_short = f"held {near['m']:.0f} m from the target, {off:.0f} m short of the point: the drone " \
                              f"keeps {least:g} m from the target"
        elif off > 2.0 * float(getattr(P.config, "tol_reach_dist_meters", 3.0)):
            self.fell_short = f"the point was not reached in {seconds:.0f} s: {off:.0f} m off it"
        return f"{off:.1f} m off the point"

    def _do_go_to(self, params):
        self._need_air()
        return self._fly_to(self._aim("go_to", params, self._ghost()))       # from where the drone is now

    def _do_move(self, params):
        self._need_air()
        return self._fly_to(self._aim("move", params, self._ghost()))

    def _do_create_plan(self, params):
        """The plan's steps in a row, each through the rules again from where the drone then is. Whatever ends a step
        before its end ends the plan."""
        P, record = self.parent, self.current
        steps = record["plan"]
        why = None
        for step in steps:
            if P.interrupt or P.should_be_closed:
                break
            with self.lock:
                step.update(state="running", t=self.seconds())
            self.note("system", "flight", f"Step {step['n']} of {len(steps)}: {step['text']}", command=record["id"])
            self.fell_short, note = None, None
            name, asked = (step["fly"]["name"], step["fly"]["params"]) if step["fly"] else (step["name"], step["params"])
            try:
                checked = self._params(name, asked, plan_step=True)
                self._air(name, self._ghost())
                step["result"] = getattr(self, "_do_" + name)(checked)
                state = self.why_interrupted if P.interrupt and self.why_interrupted else \
                    "ended" if self.fell_short else "done"
                note = self.fell_short
            except Refused as refusal:
                state, note = "refused", refusal.reason
            except Exception as error:
                state, note = "failed", f"{type(error).__name__}: {error}"
            with self.lock:
                step.update(state=state, t_end=self.seconds(), note=note)
            if state != "done":
                why = f"step {step['n']} of {len(steps)} {state}" + (f": {note}" if note else "")
                break
            if self.airborne:
                self._settle()
        with self.lock:
            for step in steps:
                if step["state"] == "waiting":
                    step["state"] = "not flown"
        if why and not P.interrupt:
            self.fell_short = why                     # the plan ended by itself, short of its end
        return why or f"{len(steps)} steps flown"

    def _do_find_target(self, params):
        self._need_air()
        seconds = params.get("seconds", float(self.cfg["defaults"]["find_seconds"]))
        if self.parent.MissionManager.fly_find(max_duration=seconds):
            return "the target is in the camera's view"
        if self.parent.interrupt:
            return None
        self.fell_short = f"the target was not seen in {seconds:g} s"
        return self.fell_short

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

    def _do_set_follow(self, params):
        return self._follow_set(params, apply=True)

    def _do_set_target_speed(self, params):
        controller = self.parent.Controller_Target
        controller.PID.config.v_max = params["speed"]
        controller.update_config(controller.PID.config)
        if self.steer is not None:                # steered by hand: its speed along its course
            self.steer.update(speed=float(params["speed"]), side=0.0)
            self._steer_apply()

    def _do_reset_target(self, params):
        if params.get("circuit"):
            self.parent.config.circuit_target = params["circuit"]
        self.steer = self.steer_sent = None       # off the hand: back on its circuit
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
                        "by_hand": self.steer is not None,      # a person steers it: no circuit
                        "circuit": getattr(config, "circuit_target", None),
                        "in_camera_view": getattr(P, "ROI", None) is not None}
                if self.steer is not None:
                    seen.update(speed=round(math.hypot(self.steer["speed"], self.steer["side"]), 1),
                                course=round(self.steer["course"]) % 360, circuit=None)
                if position is not None:
                    east, north = target[0] - position[0], target[1] - position[1]
                    seen.update(metres=round(math.dist([float(v) for v in target[:3]], [float(v) for v in position[:3]]), 1),
                                bearing=round(math.degrees(math.atan2(east, north)) % 360))
            now = self.seconds()
            events = [{k: j[k] for k in ("t", "who", "kind", "text")} for j in self.journal
                      if j["kind"] not in ("chat", "plan") and j["t"] >= now - RECENT_S]
            def brief(r):
                out = r and {"id": r["id"], "command": r["text"], "author": r["author"]}
                if r and "plan" in r:                 # a plan: which step it is at, and what is left
                    at = next((s["n"] for s in r["plan"] if s["state"] == "running"), None)
                    out["plan"] = {"steps": len(r["plan"]), "at_step": at,
                                   "left": [s["text"] for s in r["plan"] if s["state"] == "waiting"]}
                return out

            return {"schema_version": 3, "seconds": now,
                    "run": "console" if self.live else "a fixed mission (flights are not commanded)",
                    "ending": bool(getattr(P, "should_be_closed", False)),
                    "doing": DOING[self.current["name"]] if self.current else
                             ("holding" if self.airborne else "on the ground") if self.live else "flying its mission",
                    "airborne": self.airborne if self.live else None,
                    "drone": drone, "target": seen,
                    "follow": planner and {"mode": planner.mode, "lap": getattr(planner.PID, "current_lap_id", None),
                                           "distance_m": getattr(config, "follow_distance_m", None),
                                           "min_distance_m": getattr(config, "follow_min_distance_m", None),
                                           "hold_s": getattr(config, "follow_hold_s", None),
                                           "laps_flown": self.laps_flown,      # read_laps: each of them
                                           "held": bool(planner.party),
                                           "too_close": bool(getattr(planner, "too_close", False)),
                                           "lost": bool(planner.mission_failed) and
                                                   not getattr(planner, "too_close", False)},
                    "camera": {"pitch": config.cam_pitch_deg, "fov": config.fov_deg},
                    "flying": brief(self.current), "waiting": [brief(r) for r in self.queue],
                    "rules": [{"rule": r["id"], "text": r["text"], "fired": r["fired"]} for r in self.rules],
                    "places": [{"name": HOME, "east": 0.0, "north": 0.0}] + self._places_list(),
                    "limits": self.limits, "circuits": list(CIRCUITS), "target_circuits": list(TARGET_CIRCUITS),
                    "last_minute": events[-RECENT_MAX:]}

    def view(self, since=0):
        """What the page polls: the state and the journal's new lines."""
        with self.lock:
            return {"state": self.read_state(), "journal": self.journal[max(0, int(since)):],
                    "journal_size": len(self.journal)}

    def setup(self):
        """What does not change during a run."""
        engine = {"ROS2": "PX4", "Native": "native"}.get(getattr(getattr(self.parent, "Controller", None), "name", None), "point masses")
        return {"catalog": catalog(self.limits), "limits": self.limits, "defaults": self.cfg["defaults"], "engine": engine,
                "anchor": self.cfg["anchor"], "map": self.cfg.get("map", "photo"), "circuits": list(CIRCUITS), "target_circuits": list(TARGET_CIRCUITS),
                "directions": list(DIRECTIONS), "plan_steps": list(PLAN_STEPS), "conditions": list(CONDITIONS)}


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
        # feed: this run serves the simulator's own picture (/video_feed); the page's demo does not
        # new_session: this run can start its session anew from the page (console_demo.py); a real run is one session
        return jsonify(dict(console.setup(), feed="video_feed" in app.view_functions,
                            new_session="console_new_session" in app.view_functions))

    @app.route("/api/console/mission")
    def console_mission():                    # each line of the operator and what came of it, as cards
        import utils_console_mission
        return jsonify(utils_console_mission.cards(console, agent))

    @app.route("/api/console/read")
    def console_read():                       # word for word what the agent is given
        return jsonify(console.read_state())

    @app.route("/api/console/laps")
    def console_laps():                       # word for word what the agent's read_laps is given
        return jsonify(console.read_laps())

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
