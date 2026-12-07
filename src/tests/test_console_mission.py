"""The Mission panel's cards: a line of the operator, the calls it became, a plan's steps and how each was flown.
A scripted model, a simulated experiment: no paid call, no PX4.

    cd src && python -m unittest discover -s tests -v
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import utils_console
import utils_console_agent
import utils_console_mission
from fake_experiment import FakeExperiment
from test_console_agent import Model, call, reply, text

PLAN = [{"name": "go_to", "params": {"place": "A"}}, {"name": "follow"}, {"name": "return_home"}, {"name": "land"}]


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.experiment = FakeExperiment()
        self.console = self.experiment.Console = utils_console.Console(self.experiment)
        self.console.live = self.experiment.console_mode = True
        self.experiment.Controller_Target.PID.config.v_max = 0.0     # the target stands still, 150 m to the east
        frame = self.experiment.frame

        def still():
            frame()
            self.experiment.target_current = [150.0, 0.0, 12.0]
        self.experiment.frame = still
        still()

    def agent(self, *replies):
        self.model = Model(*replies)
        self.speaker = utils_console_agent.Agent(self.console, client=self.model, background=False)
        return self.speaker

    def cards(self):
        return utils_console_mission.cards(self.console, getattr(self, "speaker", None))["cards"]

    def run_all(self):
        while self.console.step():
            pass

    def test_a_line_that_became_a_plan_is_one_card_with_a_row_a_step(self):
        agent = self.agent(reply(call("a", "create_plan", steps=PLAN)), reply(text("Flying to A, then following.")))
        agent.say("лети в точку A, найди цель и следуй за ней, потом домой и садись")
        self.assertIn("Sent: create_plan(4 steps): 1) go_to(place=A): flies to A; 2) follow(); 3) return_home(); 4) land()",
                      [j["text"] for j in self.console.journal if j["kind"] == "plan"])
        card = self.cards()[0]
        self.assertEqual((card["who"], card["said"][:12], card["state"]), ("agent", "лети в точку", "running"))
        self.assertEqual(card["outcome"], "waiting for its turn")
        self.assertEqual(card["answer"]["words"], ["Flying to A, then following."])
        self.assertEqual(card["answer"]["model_calls"], 2)
        self.assertEqual([s["state"] for s in card["calls"][0]["steps"]], ["waiting"] * 4)
        self.run_all()
        card = self.cards()[0]
        self.assertEqual(card["state"], "done")
        self.assertTrue(card["outcome"].startswith("done in "))
        made = card["calls"][0]
        self.assertEqual(made["fn"], "create_plan(4 steps)")
        self.assertEqual(made["steps"][0]["text"], "flies to A")
        self.assertEqual([(s["n"], s["fn"], s["state"], s["odd"]) for s in made["steps"]],
                         [(1, "go_to(place=A)", "done", False), (2, "follow()", "done", False),
                          (3, "return_home()", "done", False), (4, "land()", "done", False)])
        self.assertTrue(all(s["took"] is not None for s in made["steps"]))

    def test_a_running_plan_says_its_step_and_a_stopped_one_where_it_was_cut(self):
        self.agent(reply(call("a", "create_plan", steps=PLAN)), reply(text("On the way."))).say("fly the plan")
        seen, inner = [], self.experiment.frame

        def frame():
            inner()
            if not seen and self.experiment.position[0] > 30:        # on the way to A
                seen.append(self.cards()[0])
                self.console.command("hold", {}, "operator")
        self.experiment.frame = frame
        self.run_all()
        self.assertEqual((seen[0]["state"], seen[0]["outcome"]), ("running", "running: step 1 of 4"))
        plan, hold = self.cards()
        self.assertEqual(plan["state"], "stopped")
        self.assertEqual(plan["outcome"], "create_plan(4 steps) stopped: at step 1 of 4")
        self.assertEqual([s["state"] for s in plan["calls"][0]["steps"]], ["stopped", "not flown", "not flown", "not flown"])
        self.assertEqual((hold["who"], hold["title"], hold["state"]), ("operator", "by the controls", "done"))

    def test_a_plan_that_ended_short_says_at_which_step_and_why(self):
        def lost():
            self.experiment.MissionPlanner2D.mission_failed = True
        self.experiment.MissionManager.cycle_fly_follow = lost
        self.agent(reply(call("a", "create_plan", steps=PLAN)), reply(text("Going."))).say("fly the plan")
        self.run_all()
        card = self.cards()[0]
        self.assertEqual(card["state"], "ended")
        self.assertEqual(card["outcome"], "create_plan(4 steps) ended: step 2 of 4 ended: the target is lost")
        row = card["calls"][0]["steps"][1]
        self.assertEqual((row["state"], row["odd"], row["note"]), ("ended", True, "the target is lost"))

    def test_a_refusal_put_right_a_question_a_stop_word_and_a_button_are_cards_too(self):
        agent = self.agent(reply(call("a", "set_speed", speed=50)), reply(call("b", "set_speed", speed=20)),
                           reply(text("20 m/s is the most: set.")),
                           reply(call("c", "read_state")), reply(text("It is on the ground.")))
        agent.say("speed 50")
        self.experiment.process_key(None)
        agent.say("where is the drone?")
        self.console.command("takeoff", {}, "operator")
        agent.say("стоп")
        speed, question, button, stop = self.cards()
        self.assertEqual([c["state"] for c in speed["calls"]], ["refused", "done"])
        self.assertIn("outside 0.2 to 20 m/s", speed["calls"][0]["why"])
        self.assertEqual(speed["calls"][0]["fn"], "set_speed(speed=50)")
        self.assertEqual(speed["state"], "done")
        self.assertIn("1 call refused by the rules first, then put right", speed["outcome"])
        self.assertEqual((question["state"], question["reads"], question["calls"]), ("answered", 1, []))
        self.assertEqual((button["title"], button["calls"][0]["fn"], button["state"]), ("by the controls", "takeoff()", "stopped"))       # the stop word emptied the queue
        self.assertEqual((stop["said"], stop["answer"]["model_calls"], stop["calls"][0]["fn"]), ("стоп", 0, "hold()"))

    def test_commands_stopped_while_the_agent_answers_are_shown_as_not_sent(self):
        agent = self.agent(reply(call("a", "follow")), reply(text("Stopped, nothing was sent.")))
        self.model.during = lambda: (self.console.command("hold", {}, "operator") if len(self.model.sent) == 1 else None)
        agent.say("follow the target")
        card = next(c for c in self.cards() if c["who"] == "agent")
        self.assertEqual((card["calls"][0]["state"], card["state"]), ("not sent", "not sent"))
        self.assertIn("not sent", card["calls"][0]["why"])


if __name__ == "__main__":
    unittest.main()
