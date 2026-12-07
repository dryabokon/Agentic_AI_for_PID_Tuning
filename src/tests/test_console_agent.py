"""The agent's rules with a scripted model: what is sent (at once, nobody is asked), what never is. No paid call.

    cd src && python -m unittest discover -s tests -v
"""
import json
import os
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import utils_console
import utils_console_agent
from fake_experiment import FakeExperiment


def text(words):
    return SimpleNamespace(type="text", text=words)


def call(ident, tool, **params):
    return SimpleNamespace(type="tool_use", id=ident, name=tool, input=params)


def reply(*blocks, stop=None):
    stop = stop or ("tool_use" if any(b.type == "tool_use" for b in blocks) else "end_turn")
    return SimpleNamespace(content=list(blocks), stop_reason=stop, usage=SimpleNamespace(input_tokens=10, output_tokens=5))


class Model:
    """Stands in for the Anthropic client: answers with what the test scripted, keeps what it was sent."""

    def __init__(self, *replies):
        self.replies, self.sent, self.during = list(replies), [], None
        self.beta = SimpleNamespace(messages=SimpleNamespace(create=self.create))

    def create(self, **request):
        self.sent.append(json.loads(json.dumps(request, default=lambda block: vars(block))))
        if self.during:
            self.during()
        answer = self.replies.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return answer


class AgentTests(unittest.TestCase):
    def setUp(self):
        self.experiment = FakeExperiment()
        self.console = self.experiment.Console = utils_console.Console(self.experiment)
        self.console.live = self.experiment.console_mode = True

    def agent(self, *replies):
        self.model = Model(*replies)
        return utils_console_agent.Agent(self.console, client=self.model, background=False)

    def chat(self):
        return [(j["who"], j["kind"], j["text"]) for j in self.console.journal if j["kind"] in ("chat", "plan")]

    def results(self, request=-1):
        return [b for b in self.model.sent[request]["messages"][-1]["content"] if b["type"] == "tool_result"]

    def test_the_tools_are_exactly_the_catalog(self):
        agent = self.agent()
        self.assertEqual([t["name"] for t in agent.tools],       # but the red player's own: the target by hand
                         [entry["name"] for entry in utils_console.catalog() if not entry.get("player")])
        self.assertNotIn("target", [t["name"] for t in agent.tools])
        for tool in agent.tools:
            self.assertFalse(tool["input_schema"]["additionalProperties"])
        self.assertIn("then", next(t for t in agent.tools if t["name"] == "follow")["input_schema"]["properties"])
        self.assertNotIn("then", next(t for t in agent.tools if t["name"] == "hold")["input_schema"]["properties"])

    def test_a_tool_says_the_limits_the_rule_refuses_by(self):
        speed = next(t for t in self.agent().tools if t["name"] == "set_speed")["input_schema"]["properties"]["speed"]
        limits = self.console.limits
        self.assertEqual((speed["minimum"], speed["maximum"]), (limits["speed_min"], limits["speed_max"]))
        self.assertIn("(0.2 to 20 m/s)", speed["description"])
        for entry in utils_console.catalog(limits):             # each bound told is the bound the rule refuses by
            alone = sum(1 for param in entry["params"] if param["required"]) == 1      # nothing else is needed
            for param in entry["params"]:
                if "min" in param and param["required"] and alone:
                    record = self.console.command(entry["name"], {param["name"]: param["max"] + 1}, "operator")
                    self.assertEqual(record["state"], "refused", entry["name"])
                    self.assertEqual(record["instead"][param["name"]], param["max"])

    def test_an_agent_is_made_of_a_prompt_file_and_the_tools_named(self):
        agent = utils_console_agent.Agent(self.console, client=Model(reply(call("a", "takeoff")), reply(text("No."))),
                                          background=False, prompt_path=utils_console_agent.PROMPT,
                                          tools=("read_state", "hold", "follow"))
        self.assertEqual([t["name"] for t in agent.tools], ["read_state", "hold", "follow"])
        self.assertTrue(agent.system.startswith("You are the operator's assistant at a console"))
        agent.say("take off")                                   # a tool it was not given: nothing is sent
        self.assertEqual(self.console.records, [])
        self.assertEqual(agent.client.sent[0]["system"], agent.system)
        with self.assertRaises(ValueError):                     # the red player's own is nobody's tool
            utils_console_agent.Agent(self.console, tools=("target",))

    def test_a_line_becomes_commands_sent_at_once_through_the_rules(self):
        agent = self.agent(reply(call("a", "fly_circuit", name="square", radius=40),
                                 call("b", "return_home", then=True), call("c", "land", then=True)),
                           reply(text("Flying the square, then home and landing.")))
        agent.say("сделай квадрат 40 метров, потом домой и садись")
        self.assertEqual([r["name"] for r in self.console.queue], ["fly_circuit", "return_home", "land"])
        self.assertEqual({r["author"] for r in self.console.queue}, {"agent"})
        request = self.model.sent[0]
        self.assertEqual(request["model"], "claude-opus-5-5")
        self.assertIn("Console state: ", request["messages"][0]["content"][0]["text"])      # every line carries the read
        self.assertEqual([r.get("is_error") for r in self.results()], [False, False, False])
        self.assertIn(("agent", "plan", "Sent: fly_circuit(name=square, radius=40, laps=1) · return_home() after what is flown"
                                        " · land() after what is flown"), self.chat())
        self.assertEqual(self.chat()[-1], ("agent", "chat", "Flying the square, then home and landing."))
        self.assertEqual(agent.status, "idle")
        while self.console.step():
            pass
        self.assertEqual([r["state"] for r in self.console.records], ["done"] * 3)

    def test_a_refusal_goes_back_to_the_model_with_the_allowed_value_and_is_said(self):
        agent = self.agent(reply(call("a", "set_speed", speed=50)), reply(call("b", "set_speed", speed=20)),
                           reply(text("20 m/s is the most: set.")))
        agent.say("speed 50")
        refused = self.results(1)[0]
        self.assertTrue(refused["is_error"])
        self.assertEqual(json.loads(refused["content"])["instead"], {"speed": 20})
        self.assertTrue(any(kind == "chat" and words.startswith("Refused: ") for _, kind, words in self.chat()))
        self.experiment.process_key(None)
        self.assertEqual(self.experiment.config.v_max, 20.0)

    def test_a_stop_word_holds_by_code_without_a_model_call(self):
        agent = self.agent()
        self.console.command("follow")
        agent.say("Стоп!")
        self.assertEqual(self.model.sent, [])
        self.assertEqual(self.console.queue, [])
        self.assertEqual(self.console.records[-1]["name"], "hold")

    def test_stop_pressed_while_the_model_answers_sends_nothing_of_that_answer(self):
        agent = self.agent(reply(call("a", "follow")), reply(text("Stopped, nothing was sent.")))
        self.model.during = lambda: (self.console.command("hold", {}, "operator") if len(self.model.sent) == 1 else None)
        agent.say("follow the target")
        self.assertEqual(self.console.queue, [])
        self.assertTrue(self.results()[0]["is_error"])
        self.assertIn("nothing was sent", self.results()[0]["content"])
        self.assertNotIn("follow", [r["name"] for r in self.console.records])

    def test_a_question_is_answered_from_the_state_and_read_state_changes_nothing(self):
        agent = self.agent(reply(call("a", "read_state")), reply(text("It is on the ground.")))
        agent.say("where is the drone?")
        self.assertEqual(json.loads(self.results()[0]["content"])["doing"], "on the ground")
        self.assertEqual(self.console.records, [])

    def test_a_failed_call_is_said_and_the_history_stays_sendable(self):
        agent = self.agent(RuntimeError("the network is down"), reply(text("Hello.")))
        agent.say("hello")
        self.assertIn("could not answer", self.chat()[-1][2])
        self.assertEqual((agent.status, agent.history), ("idle", []))
        agent.say("hello again")
        self.assertEqual(self.chat()[-1][2], "Hello.")
        self.assertEqual([m["role"] for m in agent.history], ["user", "assistant"])

    def test_a_refused_request_and_too_many_steps_end_the_turn(self):
        agent = self.agent(reply(stop="refusal"))
        agent.say("something")
        self.assertEqual(self.chat()[-1][2], "I cannot help with that request.")
        self.assertEqual(agent.history, [])
        agent = self.agent(*[reply(call(str(n), "read_state")) for n in range(utils_console_agent.MAX_STEPS)])
        agent.say("loop")
        self.assertIn("too many steps", self.chat()[-1][2])
        self.assertEqual(agent.status, "idle")
        self.assertEqual(agent.history, [])

    def test_without_a_client_the_agent_says_why_and_the_console_works(self):
        agent = utils_console_agent.Agent(self.console, background=False)
        agent.tried, agent.client, agent.why = True, None, "no key"
        with self.assertRaises(utils_console.Refused):
            agent.say("take off")
        self.assertEqual(agent.view(), {"status": "off", "why": "no key"})
        self.assertEqual(self.console.command("takeoff")["state"], "waiting")


if __name__ == "__main__":
    unittest.main()
