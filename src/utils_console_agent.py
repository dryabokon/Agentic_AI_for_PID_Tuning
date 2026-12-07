"""The operator console's agent: a typed or spoken line becomes commands of the console's own catalog.

The operator's line goes to a model (Claude, the Messages API); it answers or asks for commands. Its tools are exactly
utils_console.catalog(): one tool per command and per read, nothing else (no shell, no files, no network). What it may
do is decided in code, not by the model:

    a command                       sent at once, console.command(..., author="agent"): the console's rules check it as
                                    they check a button's, nobody is asked to confirm. What was sent is said in the chat
                                    in the console's own words ("Sent: ...").
    stop / стоп / cancel            hold, by code, before any model call: a stop never waits for an answer
    STOP while the model answers    the commands of that answer are not sent
    a read (read_state, read_laps)  answered at once; every line also carries read_state, so a question of the
                                    state needs no call
    a refusal                       goes back to the model with the allowed alternative and is said in the chat

A task of several steps is one command, create_plan: the model writes the steps, the console checks them whole and
flies them; the model is not called while a plan is flown. What must happen later by itself is one command too, when:
the model writes the condition and the steps, the console watches and fires; the model is not called then either.

The dialogue is written into the console's journal (kind "chat" / "plan"), so the page shows it and the run keeps it.
Each line of the operator is also kept as a turn (the line, the model calls, what the model said before its calls:
how it read the line, the commands it became): the page's Mission panel is drawn of them (utils_console_mission.py).
An agent is made of three things named where it is made, Agent(console, prompt_path=PROMPT, tools=TOOLS): the
console it commands, its instructions (a text file, agents/agent_console.md) and the names of the catalog's commands it
may call (all of them but the red player's, unless fewer are named). A tool's description, its parameters and their
limits are not written here: tools() builds them of the catalog and the console's limits.
With no key or no `anthropic` package the agent is off, says why, and the console works by its buttons.
The model is injected (Agent(console, client=...)), so the tests script it (src/tests/test_console_agent.py).
"""
import json
import threading
import time
from pathlib import Path

import utils_console

STOP_WORDS = {"stop", "cancel", "hold", "halt", "стоп", "отмена", "стой", "замри", "стій", "зупинись"}
MAX_STEPS = 6            # model calls in one turn
MAX_TEXT = 1000          # characters of one operator line
KINDS = {"number": {"type": "number"}, "integer": {"type": "integer"}, "bool": {"type": "boolean"},
         "text": {"type": "string"}, "place": {"type": "string"},
         "circuit": {"type": "string", "enum": list(utils_console.CIRCUITS)},
         "target_circuit": {"type": "string", "enum": list(utils_console.TARGET_CIRCUITS)},
         "direction": {"type": "string", "enum": list(utils_console.DIRECTIONS)},
         "condition": {"type": "string", "enum": list(utils_console.CONDITIONS)},
         "steps": {"type": "array", "items": {"type": "object", "properties": {
             "name": {"type": "string", "enum": list(utils_console.PLAN_STEPS) + ["repeat"]},
             "params": {"type": "object"}}, "required": ["name"]}},
         "rule_steps": {"type": "array", "items": {"type": "object", "properties": {
             "name": {"type": "string", "enum": list(utils_console.PLAN_STEPS) + ["hold"]},
             "params": {"type": "object"}}, "required": ["name"]}}}

PROMPT = Path(__file__).resolve().parent / "agents" / "agent_console.md"      # the agent's instructions
TOOLS = tuple(entry["name"] for entry in utils_console.catalog() if not entry.get("player"))    # all but the red player's


def tools(names=TOOLS, limits=None):
    """The catalog as the model's tools: one per command named, its parameters typed from their kinds and, with the
    console's limits, bounded as the rules bound them."""
    catalog = {entry["name"]: entry for entry in utils_console.catalog(limits)}
    out = []
    for name in names:
        entry = catalog.get(name)
        if entry is None or entry.get("player"):  # the red player's own (the target by hand): never the agent's
            raise ValueError(f"{name} is not a command an agent may be given: there are {', '.join(TOOLS)}")
        properties, required = {}, []
        for param in entry["params"]:
            properties[param["name"]] = dict(KINDS[param["kind"]], description=param["help"])
            if "min" in param:                    # what the rule allows: the model sees it before it asks
                properties[param["name"]].update(minimum=param["min"], maximum=param["max"],
                                                 description=f"{param['help']} ({param['min']:g} to {param['max']:g} {param['unit']})".replace(" )", ")"))
            if param["required"]:
                required.append(param["name"])
        note = {"read": " (only reads: changes nothing)", "now": " (done at once)", "set": " (done at once)",
                "flight": " (a flight: replaces the one being flown, unless then=true)"}[entry["kind"]]
        out.append({"name": entry["name"], "description": entry["title"] + note,
                    "input_schema": {"type": "object", "properties": properties, "required": required,
                                     "additionalProperties": False}})
    return out


def make_client():
    """(client, None), or (None, why there is none). The key: the environment, the repo's .env, or the SDK's own
    sign-in (`ant auth login`)."""
    try:
        import anthropic
    except ImportError:
        return None, "the anthropic package is not installed in this python (pip install anthropic)"
    key = utils_console.env_value("ANTHROPIC_API_KEY")
    try:
        # an answer is seconds; a call that hangs is given up after 30 s and asked again, at most twice
        options = {"timeout": 30.0, "max_retries": 2}
        return (anthropic.Anthropic(api_key=key, **options) if key else anthropic.Anthropic(**options)), None
    except Exception as error:                 # no key and no sign-in
        return None, f"no credentials: put ANTHROPIC_API_KEY into .env or run `ant auth login` ({type(error).__name__})"


class Agent:
    definitions = staticmethod(tools)

    def __init__(self, console, client=None, background=True, prompt_path=PROMPT, tools=TOOLS):
        """prompt_path: the instructions, a text file. tools: the names of the catalog's commands this agent may call."""
        self.console = console
        self.system = Path(prompt_path).read_text(encoding="utf-8").strip()
        self.cfg = dict({"enabled": True, "model": "claude-opus-5-5", "effort": "low", "max_tokens": 8000},
                        **console.cfg.get("agent", {}))
        self.background = background      # False: a turn runs in the caller's thread (tests)
        self.lock = threading.RLock()
        self.client, self.why = client, None
        self.tried = client is not None
        self.status = "idle"              # idle / thinking
        self.history = []
        self.stopped = None               # why the answer being written must send nothing (STOP was pressed)
        self.tools = self.definitions(tools, console.limits)
        self.allowed = {tool["name"] for tool in self.tools}
        self.calls = []                   # every model call: seconds, stop reason, what was asked, tokens
        self.turns = []                   # a line of the operator each: what was answered and which commands it became
        console.on_stop = self.stop

    # ----------------------------------------------------------------------------------------------- what the page reads
    def view(self):
        with self.lock:
            if not self.cfg["enabled"]:
                return {"status": "off", "why": "switched off in configs/console.json"}
            if self.tried and self.client is None:
                return {"status": "off", "why": self.why}
            return {"status": self.status, "model": self.cfg["model"], "calls": len(self.calls)}

    def turns_all(self):
        """The turns as data, for the Mission panel."""
        with self.lock:
            return [dict(turn, said=list(turn["said"]), why=list(turn["why"]), calls=list(turn["calls"]),
                         tools=[dict(t) for t in turn["tools"]])
                    for turn in self.turns]

    def _turn_new(self, text):
        turn = {"id": len(self.turns), "order": self.console.order(), "t": self.console.seconds(), "text": text,
                "seconds": None, "said": [], "why": [],      # why: what it said before it called its tools
                "calls": [], "tools": []}
        self.turns.append(turn)
        return turn

    def _turn_end(self):
        turn = self.turns[-1]
        if turn["seconds"] is None:
            turn["seconds"] = round(self.console.seconds() - turn["t"], 1)

    def _say(self, words):
        """The agent's words: into the chat and into the turn being answered."""
        self.console.say("agent", words)
        if self.turns:
            self.turns[-1]["said"].append(words)

    # ----------------------------------------------------------------------------------------------- the operator's side
    def say(self, text):
        """The operator's line: a new turn of the model. A stop word holds by code, with no model call."""
        if not isinstance(text, str) or not text.strip():
            raise utils_console.Refused("type or say something first")
        text = text.strip()
        if len(text) > MAX_TEXT:
            raise utils_console.Refused(f"one line is at most {MAX_TEXT} characters")
        with self.lock:
            if text.lower().strip(" .!") in STOP_WORDS:          # a stop never waits for the model
                self.console.say("operator", text)
                turn = self._turn_new(text) if self.status != "thinking" else None
                record = self.console.command("hold", {}, "operator")
                self.console.say("agent", "Holding: what was flown is stopped, the queue is empty.")
                if turn:                                         # a card of its own: the word, the hold, no model
                    turn.update(seconds=0.0, said=["Holding: what was flown is stopped, the queue is empty."],
                                tools=[{"name": "hold", "params": {}, "record": record["id"]}])
                if self.status != "thinking":                    # the model hears of it with the next line
                    self._user([{"type": "text", "text": text + "\n\n(The console held the drone at once on this "
                                                                "word, without asking you.)"}])
                return
            self._ready()
            if self.status == "thinking":
                raise utils_console.Refused("the agent is still answering the previous line")
            self.console.say("operator", text)
            self._turn_new(text)
            self._user([{"type": "text", "text": text + "\n\n" + self._state()}])
            self.status, self.stopped = "thinking", None
        if self.background:
            threading.Thread(target=self._turn, daemon=True).start()
        else:
            self._turn()

    def stop(self, why):
        """STOP came while the model is answering: whatever that answer asks for is not sent."""
        with self.lock:
            if self.status == "thinking":
                self.stopped = why

    # ----------------------------------------------------------------------------------------------- inside
    def _ready(self):
        if not self.cfg["enabled"]:
            raise utils_console.Refused("the agent is switched off in configs/console.json")
        if not self.tried:
            self.client, self.why = make_client()
            self.tried = True
        if self.client is None:
            raise utils_console.Refused(f"the agent is off: {self.why}")

    def _state(self):
        return "Console state: " + json.dumps(self.console.read_state(), ensure_ascii=False)

    def _user(self, content):
        """One more user turn; after an unanswered one it joins that turn."""
        if self.history and self.history[-1]["role"] == "user":
            self.history[-1]["content"].extend(content)
        else:
            self.history.append({"role": "user", "content": content})

    def _ask_model(self, messages):
        return self.client.beta.messages.create(
            model=self.cfg["model"], max_tokens=self.cfg["max_tokens"], tools=self.tools, system=self.system,
            messages=messages, output_config={"effort": self.cfg["effort"]}, cache_control={"type": "ephemeral"},
            # a request the model's safety classifiers decline is answered by the fallback model in the same call
            betas=["server-side-fallback-2026-07-01"], fallbacks="default")

    def _turn(self):
        """Model calls until it has nothing more to ask for."""
        try:
            for _ in range(MAX_STEPS):
                with self.lock:
                    messages = list(self.history)
                asked = time.monotonic()
                response = self._ask_model(messages)          # seconds: never under the lock
                with self.lock:
                    usage = getattr(response, "usage", None)
                    content = list(response.content or [])
                    calls = [b for b in content if b.type == "tool_use"]
                    self.calls.append({"seconds": round(time.monotonic() - asked, 1), "stop": response.stop_reason,
                                       "asks": [b.name for b in calls],
                                       "tokens_in": getattr(usage, "input_tokens", None),
                                       "tokens_out": getattr(usage, "output_tokens", None)})
                    self.turns[-1]["calls"].append(self.calls[-1])
                    self.console.note("agent", "model", f"model call: {self.calls[-1]['seconds']} s, "
                                      f"{response.stop_reason}" + (f", asks {', '.join(self.calls[-1]['asks'])}" if calls else ""))
                    if response.stop_reason == "refusal" or not content:
                        self.history.pop()                    # the unanswered line: as if it was never sent
                        self._repair()
                        self._say("I cannot help with that request.")
                        self._turn_end()
                        self.status = "idle"
                        return
                    self.history.append({"role": "assistant", "content": content})      # whole: thinking blocks too
                    said = " ".join(b.text.strip() for b in content if b.type == "text" and b.text.strip())
                    if said:
                        self._say(said)
                        if any(b.name not in utils_console.READS for b in calls):      # said with its commands: how it read the line, why these
                            self.turns[-1]["why"].append(said)
                    if not calls or response.stop_reason != "tool_use":
                        if response.stop_reason == "max_tokens":
                            self._say("(the answer was cut short)")
                            self._repair()
                        self._turn_end()
                        self.status = "idle"
                        return
                    self._handle(calls)
            with self.lock:
                self._say("I stop here: too many steps for one request. Ask again in smaller parts.")
                self._repair()
                self._turn_end()
                self.status = "idle"
        except Exception as error:                            # the network, the key, the service: the console goes on
            with self.lock:
                self._repair()
                if type(error).__name__ == "AuthenticationError":
                    self.client, self.tried = None, False      # the next line reads the key again
                    why = "the API does not accept the key (401): put a valid ANTHROPIC_API_KEY into .env"
                else:
                    why = f"{type(error).__name__}: {str(error)[:200]}"
                self._say(f"The agent could not answer: {why}. The console's own controls work as before.")
                self._turn_end()
                self.status = "idle"

    def _repair(self):
        """After a failed or cut turn the history must still be sendable: no tool call is left without its result,
        and no user turn without an answer."""
        while self.history and self.history[-1]["role"] == "user":
            self.history.pop()
        if self.history and any(getattr(b, "type", None) == "tool_use" for b in self.history[-1]["content"]):
            self.history.pop()
            self._repair()

    def _handle(self, calls):
        """The model's commands, sent at once through the console's rules; what they answered goes back to the model
        and, for what was sent or refused, to the operator in the console's own words."""
        results, sent, refused = [], [], []
        for call in calls:
            name, params = call.name, call.input if isinstance(call.input, dict) else {}
            tool = {"name": name, "params": params, "record": None}
            self.turns[-1]["tools"].append(tool)
            if name not in self.allowed:                       # not one of this agent's tools: nothing is sent
                results.append({"type": "tool_result", "tool_use_id": call.id, "is_error": True,
                                "content": f"there is no tool {name}: you have {', '.join(sorted(self.allowed))}"})
                continue
            if name in utils_console.READS:
                tool["read"] = True
                results.append({"type": "tool_result", "tool_use_id": call.id,       # read_state, read_laps
                                "content": json.dumps(getattr(self.console, name)(), ensure_ascii=False)})
                continue
            if self.stopped:                                   # STOP came first: nothing of this answer is sent
                tool["blocked"] = f"{self.stopped} while the agent was answering: not sent"
                results.append({"type": "tool_result", "tool_use_id": call.id, "is_error": True,
                                "content": f"{self.stopped} while you were answering: nothing was sent. The drone "
                                           "holds; wait for the operator's next line."})
                continue
            record = self.console.command(name, params, "agent")
            tool["record"] = record["id"]
            results.append({"type": "tool_result", "tool_use_id": call.id, "is_error": record["state"] == "refused",
                            "content": json.dumps({k: record[k] for k in ("state", "text", "instead", "says", "steps")
                                                   if record.get(k) is not None or k == "state"}, ensure_ascii=False)})
            if record["state"] == "refused":
                refused.append(f"{name}: {record['text']}")
            else:                                              # a plan: its steps, as the console read them
                sent.append(record["text"] + (": " + "; ".join(f"{n + 1}) {words}" for n, words in enumerate(record["steps"]))
                                              if record.get("steps") else ""))
        if refused:                                            # the operator hears of a refusal from the rule itself
            self.console.say("agent", "Refused: " + " · ".join(refused))
        if sent:
            self.console.say("agent", "Sent: " + " · ".join(sent), kind="plan")
        only_reads = all(call.name == "read_state" for call in calls)             # the result is the state
        self._user(results if only_reads else results + [{"type": "text", "text": self._state()}])
