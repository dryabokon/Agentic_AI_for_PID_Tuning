"""The operator console's agent: a typed or spoken line becomes commands of the console's own catalog.

The operator's line goes to a model (Claude, the Messages API); it answers or asks for commands. Its tools are exactly
utils_console.catalog(): one tool per command and per read, nothing else (no shell, no files, no network). What it may
do is decided in code, not by the model:

    a command                       sent at once, console.command(..., author="agent"): the console's rules check it as
                                    they check a button's, nobody is asked to confirm. What was sent is said in the chat
                                    in the console's own words ("Sent: ...").
    stop / стоп / cancel            hold, by code, before any model call: a stop never waits for an answer
    STOP while the model answers    the commands of that answer are not sent
    a read (read_state)             answered at once; every line also carries the same read, so a question needs no call
    a refusal                       goes back to the model with the allowed alternative and is said in the chat

The dialogue is written into the console's journal (kind "chat" / "plan"), so the page shows it and the run keeps it.
With no key or no `anthropic` package the agent is off, says why, and the console works by its buttons.
The model is injected (Agent(console, client=...)), so the tests script it (src/tests/test_console_agent.py).
"""
import json
import threading
import time

import utils_console

STOP_WORDS = {"stop", "cancel", "hold", "halt", "стоп", "отмена", "стой", "замри", "стій", "зупинись"}
MAX_STEPS = 6            # model calls in one turn
MAX_TEXT = 1000          # characters of one operator line
KINDS = {"number": {"type": "number"}, "integer": {"type": "integer"}, "bool": {"type": "boolean"},
         "circuit": {"type": "string", "enum": list(utils_console.CIRCUITS)},
         "target_circuit": {"type": "string", "enum": list(utils_console.TARGET_CIRCUITS)}}

SYSTEM = """You are the operator's assistant at a console that commands one simulated drone in a civil research \
simulation: it takes off, follows a simulated target drone by its camera from a distance, flies figures, holds, \
returns and lands. The \
operator types or speaks short lines, often informal, in any language (a spoken line may carry recognition mistakes: \
read it by its sense); answer in the operator's language, in one or two short sentences, plain text without markdown.

Your tools are the console's commands and read_state. Every user message ends with the console's current state, exactly \
what read_state returns: what the drone is doing, where it is (x east and y north of the start point, height up, in \
metres; headings and bearings are degrees clockwise from north), the target (where it is, how far, on which bearing, \
whether the camera sees it), the follow (lap, the follow distance and the minimum, held, too_close, lost), the flight \
being flown and the flights waiting, the \
limits, the last minute's events.

How this console works:
- Call the tools for what the operator asked. Never ask the operator to confirm: a command is sent at once and the \
console's rules check it. A tool result tells you what happened: accepted, or refused by a rule.
- The drone flies one flight at a time. A new flight command replaces the one being flown. Steps in a row (fly a \
square, then come home and land) are several tool calls in one reply: the first as it is, each later one with then=true, \
so that it waits for its turn. Without then=true only the last would be flown.
- follow, run_laps and fly_circuit take off by themselves when the drone is on the ground: do not send takeoff first.
- follow keeps the target in the camera's frame from the follow distance, until it has been held there for the hold \
time or is lost; the drone backs away when the target is nearer, and a lap fails when it comes nearer than the \
minimum distance. The drone never flies up to the target. run_laps does it several times: before \
each lap the console puts the target ahead of the drone. fly_circuit flies a figure (the state lists them) of a radius \
in metres, from where the drone is.
- hold stops what is flown and empties the queue. The speeds, the camera's tilt and the target's commands are done at \
once, whatever is flown.
- When a rule refuses a command, say why in a few words. If the refusal carries an allowed alternative (`instead`), \
call the command with it and say in your answer what was sent instead of what was asked.
- For a question, answer from the newest state and its numbers; call read_state only when you need it fresher. An \
earlier state in this conversation is the past. What the state does not hold (a battery, the weather, what the camera \
shows besides the target) the console does not know: say so, never guess. Never compute positions yourself.
- If the request is unclear or names something that does not exist, ask one short question.
- After the tools have run, confirm in one short sentence. Do not repeat the numbers of what was sent."""


def tools():
    """The catalog as the model's tools: one per command, its parameters typed from their kinds."""
    out = []
    for entry in utils_console.catalog():
        properties, required = {}, []
        for param in entry["params"]:
            properties[param["name"]] = dict(KINDS[param["kind"]], description=param["help"])
            if param["required"]:
                required.append(param["name"])
        note = {"read": " (only reads: changes nothing)", "now": " (done at once)",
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
    def __init__(self, console, client=None, background=True):
        self.console = console
        self.cfg = dict({"enabled": True, "model": "claude-opus-5-5", "effort": "low", "max_tokens": 8000},
                        **console.cfg.get("agent", {}))
        self.background = background      # False: a turn runs in the caller's thread (tests)
        self.lock = threading.RLock()
        self.client, self.why = client, None
        self.tried = client is not None
        self.status = "idle"              # idle / thinking
        self.history = []
        self.stopped = None               # why the answer being written must send nothing (STOP was pressed)
        self.tools = tools()
        self.calls = []                   # every model call: seconds, stop reason, what was asked, tokens
        console.on_stop = self.stop

    # ----------------------------------------------------------------------------------------------- what the page reads
    def view(self):
        with self.lock:
            if not self.cfg["enabled"]:
                return {"status": "off", "why": "switched off in configs/console.json"}
            if self.tried and self.client is None:
                return {"status": "off", "why": self.why}
            return {"status": self.status, "model": self.cfg["model"], "calls": len(self.calls)}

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
                self.console.command("hold", {}, "operator")
                self.console.say("agent", "Holding: what was flown is stopped, the queue is empty.")
                if self.status != "thinking":                    # the model hears of it with the next line
                    self._user([{"type": "text", "text": text + "\n\n(The console held the drone at once on this "
                                                                "word, without asking you.)"}])
                return
            self._ready()
            if self.status == "thinking":
                raise utils_console.Refused("the agent is still answering the previous line")
            self.console.say("operator", text)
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
            model=self.cfg["model"], max_tokens=self.cfg["max_tokens"], tools=self.tools, system=SYSTEM,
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
                    self.console.note("agent", "model", f"model call: {self.calls[-1]['seconds']} s, "
                                      f"{response.stop_reason}" + (f", asks {', '.join(self.calls[-1]['asks'])}" if calls else ""))
                    if response.stop_reason == "refusal" or not content:
                        self.history.pop()                    # the unanswered line: as if it was never sent
                        self._repair()
                        self.console.say("agent", "I cannot help with that request.")
                        self.status = "idle"
                        return
                    self.history.append({"role": "assistant", "content": content})      # whole: thinking blocks too
                    said = " ".join(b.text.strip() for b in content if b.type == "text" and b.text.strip())
                    if said:
                        self.console.say("agent", said)
                    if not calls or response.stop_reason != "tool_use":
                        if response.stop_reason == "max_tokens":
                            self.console.say("agent", "(the answer was cut short)")
                            self._repair()
                        self.status = "idle"
                        return
                    self._handle(calls)
            with self.lock:
                self.console.say("agent", "I stop here: too many steps for one request. Ask again in smaller parts.")
                self._repair()
                self.status = "idle"
        except Exception as error:                            # the network, the key, the service: the console goes on
            with self.lock:
                self._repair()
                if type(error).__name__ == "AuthenticationError":
                    self.client, self.tried = None, False      # the next line reads the key again
                    why = "the API does not accept the key (401): put a valid ANTHROPIC_API_KEY into .env"
                else:
                    why = f"{type(error).__name__}: {str(error)[:200]}"
                self.console.say("agent", f"The agent could not answer: {why}. The console's own controls work as "
                                          "before.")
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
            if name in utils_console.READS:
                results.append({"type": "tool_result", "tool_use_id": call.id,
                                "content": json.dumps(self.console.read_state(), ensure_ascii=False)})
                continue
            if self.stopped:                                   # STOP came first: nothing of this answer is sent
                results.append({"type": "tool_result", "tool_use_id": call.id, "is_error": True,
                                "content": f"{self.stopped} while you were answering: nothing was sent. The drone "
                                           "holds; wait for the operator's next line."})
                continue
            record = self.console.command(name, params, "agent")
            results.append({"type": "tool_result", "tool_use_id": call.id, "is_error": record["state"] == "refused",
                            "content": json.dumps({k: record.get(k) for k in ("state", "text", "instead")})})
            (refused if record["state"] == "refused" else sent).append(record["text"])
        if refused:                                            # the operator hears of a refusal from the rule itself
            self.console.say("agent", "Refused: " + " · ".join(refused))
        if sent:
            self.console.say("agent", "Sent: " + " · ".join(sent), kind="plan")
        only_reads = all(call.name in utils_console.READS for call in calls)      # the result is the state
        self._user(results if only_reads else results + [{"type": "text", "text": self._state()}])
