"""The console's tools beyond flying a command: find_target, the follow settings and the laps measured (set_follow,
read_laps), and the rules the console watches by itself (when). On a simulated experiment, with a scripted model.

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
import utils_console_mission
from fake_experiment import DT, FakeExperiment
from test_console_agent import Model, call, reply, text


class Base(unittest.TestCase):
    def setUp(self):
        self.experiment = FakeExperiment()
        # the console's clock is the simulated one: a rule's seconds and a lap's seconds are the flight's own
        self.console = self.experiment.Console = utils_console.Console(self.experiment, clock=lambda: self.experiment.frames * DT)
        self.console.live = self.experiment.console_mode = True

    def run_all(self):
        while self.console.step():
            pass

    def send(self, command, **params):
        return self.console.command(command, params)

    def states(self):
        return [(r["name"], r["state"]) for r in self.console.records]

    def notes(self, kind):
        return [j["text"] for j in self.console.journal if j["kind"] == kind]


class FindTargetTests(Base):
    def test_it_takes_off_turns_until_the_camera_sees_the_target_and_holds(self):
        self.send("find_target")
        self.run_all()
        record = self.console.records[0]
        self.assertEqual((record["state"], record["result"]), ("done", "the target is in the camera's view"))
        self.assertEqual(self.experiment.calls[:2], ["takeoff", "fly_find"])
        state = self.console.read_state()
        self.assertTrue(state["target"]["in_camera_view"])
        self.assertEqual(state["doing"], "holding")
        self.assertLess(abs((state["target"]["bearing"] - state["drone"]["heading"] + 180) % 360 - 180), 26)   # it faces it

    def test_a_target_not_seen_in_its_seconds_ends_the_search_short(self):
        self.experiment.config.fov_deg = 0                       # nothing is ever in the frame
        self.send("find_target", seconds=5)
        self.run_all()
        record = self.console.records[0]
        self.assertEqual((record["state"], record["result"]), ("ended", "the target was not seen in 5 s"))
        self.assertEqual(self.send("find_target", seconds=500)["instead"], {"seconds": 120.0})

    def test_it_is_a_step_of_a_plan(self):
        steps = [{"name": name} for name in ("find_target", "follow", "return_home", "land")]
        self.send("create_plan", steps=steps)
        self.run_all()
        self.assertEqual([s["state"] for s in self.console.records[0]["plan"]], ["done"] * 4)
        self.experiment.config.fov_deg = 0                       # not found: the plan ends there, nothing is followed
        self.send("create_plan", steps=[{"name": "find_target", "params": {"seconds": 5}}, {"name": "follow"}])
        self.run_all()
        self.assertEqual([s["state"] for s in self.console.records[1]["plan"]], ["ended", "not flown"])


class FollowSettingsTests(Base):
    def test_the_distance_and_the_hold_time_are_set_and_the_next_lap_is_flown_with_them(self):
        self.send("set_follow", distance=40, hold_seconds=5)
        self.send("follow")
        self.run_all()
        self.assertEqual((self.experiment.config.follow_distance_m, self.experiment.config.follow_hold_s), (40.0, 5.0))
        lap = self.console.read_laps()["laps"][0]
        self.assertEqual((lap["result"], lap["flown_with"]["distance_m"], lap["flown_with"]["hold_s"]), ("held", 40.0, 5.0))
        self.assertGreaterEqual(lap["distance_m"]["min"], 39.9)                   # it came to 40 m, not nearer
        self.assertGreaterEqual(lap["seconds"] - lap["seconds_to_distance"], 4.5)  # and was held there for the 5 s
        self.assertEqual(self.console.read_state()["follow"]["hold_s"], 5.0)

    def test_what_is_refused(self):
        self.assertEqual(self.send("set_follow", distance=5)["instead"], {"distance": 20.0})      # the catalog's bound
        self.experiment.config.follow_min_distance_m = 25.0
        self.assertIn("between the minimum 25 m", self.send("set_follow", distance=22)["text"])   # the run's own minimum
        self.assertIn("say what changes", self.send("set_follow")["text"])
        self.assertIn("takes no min_distance", self.send("set_follow", min_distance=5)["text"])   # never the minimum
        self.assertEqual(self.send("set_follow", kp_hor=9)["instead"], {"kp_hor": 2.5})
        self.assertEqual(self.experiment.config.follow_distance_m, 30.0)

    def test_gains_are_refused_where_there_is_no_follow_controller_and_set_where_there_is_one(self):
        refused = self.send("set_follow", kp_fwd=1.5, distance=35)
        self.assertEqual(refused["state"], "refused")
        self.assertIn("no follow controller", refused["text"])
        self.assertEqual(refused["instead"], {"distance": 35.0})
        self.assertIn("gains_note", self.console.read_laps()["follow_now"])
        gains = {attr: 1.0 for attr in utils_console.GAINS.values()}
        self.experiment.pid_params = SimpleNamespace(**gains, error_hor_filtered=0.04, error_ver_filtered=-0.02)
        self.assertEqual(self.send("set_follow", kp_fwd=1.5, kd_fwd=0.1, filter=0.1)["state"], "waiting")
        self.console.pump()
        self.assertEqual((self.experiment.pid_params.PID_kp_fwd, self.experiment.pid_params.PID_kd_fwd,
                          self.experiment.pid_params.alpha_filter, self.experiment.pid_params.PID_kp_hor), (1.5, 0.1, 0.1, 1.0))
        now = self.console.read_laps()["follow_now"]
        self.assertEqual(now["gains"]["kp_fwd"], 1.5)
        self.assertNotIn("gains_note", now)

    def test_the_gains_bounds_are_the_outer_loops(self):
        try:
            from utils_agentic_outer_loop import GAIN_BOUNDS
        except ImportError as error:                              # numpy, pandas: not in this python
            self.skipTest(str(error))
        spec = utils_console.COMMANDS["set_follow"][2]
        self.assertEqual({attr: spec[key][3][:2] for key, attr in utils_console.GAINS.items()}, GAIN_BOUNDS)


class LapsTests(Base):
    def test_each_lap_of_a_follow_is_measured(self):
        self.assertEqual(self.console.read_laps()["laps"], [])
        self.send("run_laps", laps=3)
        self.run_all()
        read = self.console.read_laps()
        self.assertEqual((read["laps_flown"], read["held"], read["flying"]), (3, "3 of 3", False))
        self.assertEqual([(lap["n"], lap["lap"], lap["result"]) for lap in read["laps"]], [(1, 1, "held"), (2, 2, "held"), (3, 3, "held")])
        lap = read["laps"][0]
        self.assertEqual(lap["command"], self.console.records[0]["id"])
        self.assertGreater(lap["distance_m"]["max"], 55)          # the target was put 60 m ahead
        self.assertAlmostEqual(lap["distance_m"]["min"], 30.0, delta=0.5)
        self.assertLess(lap["kept"]["off_m"], 3.0)
        self.assertGreater(lap["seconds_to_distance"], 2.0)       # 27 m at 7.5 m/s
        self.assertEqual(lap["in_view_pct"], 100)
        self.assertIsNone(lap["frame_off_pct"])                   # point masses: no frame's errors
        self.assertEqual(len(self.notes("flight")) - len([n for n in self.notes("flight") if not n.startswith("Lap ")]), 3)
        self.assertEqual(self.console.read_state()["follow"]["laps_flown"], 3)

    def test_a_lap_says_how_it_ended(self):
        self.experiment.target_velocity = [0.0, 0.0]              # the target stands 5 m from where the drone takes off
        self.experiment.target_current = [5.0, 0.0, 60.0]
        self.send("follow")
        self.run_all()
        self.assertEqual(self.console.read_laps()["laps"][0]["result"], "too close")
        self.experiment.target_current = [200.0, 0.0, 60.0]

        frame = self.experiment.frame
        def stop_in_the_lap():
            frame()
            if self.console.lap and self.console.lap["frames"] == 5:
                self.console.command("hold")
        self.experiment.frame = stop_in_the_lap
        self.send("follow")
        self.run_all()
        laps = self.console.read_laps()
        self.assertEqual([lap["result"] for lap in laps["laps"]], ["too close", "stopped"])
        self.assertEqual(laps["held"], "0 of 2")
        self.assertIsNone(laps["laps"][1]["kept"])                # it never came to the follow distance

    def test_the_frame_s_errors_are_measured_where_there_is_a_follow_controller(self):
        self.experiment.pid_params = SimpleNamespace(**{attr: 1.0 for attr in utils_console.GAINS.values()},
                                                     error_hor_filtered=0.04, error_ver_filtered=-0.02)
        self.send("follow")
        self.run_all()
        lap = self.console.read_laps()["laps"][0]
        self.assertEqual(lap["frame_off_pct"], {"hor": 4.0, "ver": 2.0})
        self.assertEqual(lap["flown_with"]["gains"]["kp_hor"], 1.0)
        self.assertEqual(lap["gains_at_end"]["kp_hor"], 1.0)

    def test_the_agent_reads_the_laps_as_the_console_measured_them(self):
        self.send("run_laps", laps=2)
        self.run_all()
        model = Model(reply(call("a", "read_laps")), reply(text("Both laps were held.")))
        agent = utils_console_agent.Agent(self.console, client=model, background=False)
        agent.say("how were the laps?")
        result = next(b for b in model.sent[1]["messages"][-1]["content"] if b["type"] == "tool_result")
        self.assertEqual(json.loads(result["content"])["held"], "2 of 2")
        self.assertEqual(len(self.console.records), 1)            # a read sends nothing
        self.assertTrue(agent.turns[0]["tools"][0]["read"])


class RulesTests(Base):
    def airborne(self):
        self.send("takeoff")
        self.run_all()

    def test_a_rule_fires_when_its_condition_comes_true_and_its_step_replaces_what_is_flown(self):
        self.airborne()
        made = self.send("when", condition="far_from_home", metres=30, steps=[{"name": "return_home"}])
        self.assertEqual((made["state"], made["result"]), ("done", "Rule 1: when the drone is farther than 30 m from home: return_home()"))
        self.assertEqual(self.console.read_state()["rules"], [{"rule": 1, "text": made["result"][8:], "fired": 0}])
        self.send("go_to", east=100, north=0)
        self.run_all()
        self.assertEqual(self.states()[2:], [("go_to", "replaced"), ("return_home", "done")])
        self.assertEqual(self.console.records[3]["author"], "system")
        self.assertIn("Rule 1 fires: the drone is 30 m from home, farther than 30 m; the rule is removed", self.notes("rule"))
        self.assertEqual(self.console.rules, [])                  # once
        self.assertLess(self.console.read_state()["drone"]["metres_to_home"], 1.0)
        card = utils_console_mission.cards(self.console)["cards"][-1]
        self.assertEqual(card["title"], "rule 1: when the drone is farther than 30 m from home: return_home()")

    def test_several_steps_are_flown_as_a_plan(self):
        self.airborne()
        self.send("when", condition="target_farther", metres=50, steps=[{"name": "return_home"}, {"name": "land"}])
        self.assertTrue(self.console.records[-1]["result"].endswith("the condition holds already: it fires at once"))
        self.assertEqual(self.console.read_state()["rules"][0]["text"], "when the target is farther than 50 m: return_home(), land()")
        self.run_all()                                            # true at once: the target is 150 m away
        record = self.console.records[-1]
        self.assertEqual((record["name"], record["state"], [s["state"] for s in record["plan"]]), ("create_plan", "done", ["done", "done"]))
        self.assertFalse(self.console.airborne)

    def test_a_rule_s_hold_stops_the_flight_and_leaves_the_other_rules(self):
        self.airborne()
        self.send("when", condition="far_from_home", metres=399, steps=[{"name": "land"}])
        self.send("when", condition="target_nearer", metres=130, steps=[{"name": "hold"}])
        self.send("go_to", east=100, north=100)                   # towards the target: 130 m from it on the way
        self.run_all()
        self.assertEqual(self.states()[3:], [("go_to", "stopped"), ("hold", "done")])
        self.assertEqual([r["id"] for r in self.console.rules], [1])
        self.assertEqual(self.console.read_state()["doing"], "holding")

    def test_a_hold_that_somebody_sends_removes_the_rules(self):
        self.airborne()
        self.send("when", condition="far_from_home", metres=300, steps=[{"name": "return_home"}])
        self.send("when", condition="target_nearer", metres=20, steps=[{"name": "hold"}])
        self.send("hold")
        self.assertEqual(self.console.rules, [])
        self.assertIn("Hold: the queue is emptied, 2 rules removed", self.notes("command"))
        self.send("go_to", east=350, north=0)                     # nothing starts by itself after it
        self.run_all()
        self.assertEqual(self.states()[-1], ("go_to", "done"))

    def test_again_fires_each_time_the_condition_comes_true_anew(self):
        self.airborne()
        self.send("when", condition="far_from_home", metres=30, steps=[{"name": "return_home"}], again=True)
        for _ in range(2):
            self.send("go_to", east=100, north=0)
            self.run_all()
        self.assertEqual([s for s in self.states() if s[0] != "when"][1:],
                         [("go_to", "replaced"), ("return_home", "done")] * 2)
        self.assertEqual([(r["id"], r["fired"]) for r in self.console.rules], [(1, 2)])
        self.console.limits = dict(self.console.limits, rule_fires_max=3)      # and not for ever
        self.send("go_to", east=100, north=0)
        self.run_all()
        self.assertEqual(self.console.rules, [])
        self.assertIn("the rule is removed after 3 times", self.notes("rule")[-1])

    def test_rules_wait_while_the_drone_is_on_the_ground(self):
        self.send("when", condition="target_farther", metres=1, steps=[{"name": "follow"}])
        self.console.pump()
        self.assertEqual(len(self.console.records), 1)
        self.airborne()
        self.run_all()
        self.assertEqual(self.states()[1:], [("takeoff", "done"), ("follow", "done")])

    def test_target_lost_counts_the_seconds_the_camera_has_not_seen_it(self):
        self.airborne()
        self.experiment.config.fov_deg = 0                        # out of the frame from now on
        at = self.console.seconds()
        self.send("when", condition="target_lost", seconds=4, steps=[{"name": "return_home"}])
        self.send("fly_circuit", name="square", radius=40)
        self.run_all()
        fired = next(j for j in self.console.journal if j["kind"] == "rule")
        self.assertAlmostEqual(fired["t"] - at, 4.0, delta=0.2)
        self.assertEqual(self.states()[-2:], [("fly_circuit", "replaced"), ("return_home", "done")])
        self.send("when", condition="target_seen", steps=[{"name": "hold"}])      # and seen: when it is in the frame
        self.console.pump()
        self.assertEqual(len(self.console.rules), 1)
        self.experiment.config.fov_deg = 360
        self.experiment.frame()
        self.console.pump()
        self.assertEqual(self.console.rules, [])

    def test_a_fired_command_goes_through_the_rules(self):
        self.airborne()
        self.send("when", condition="target_farther", metres=50, steps=[{"name": "takeoff"}])
        self.console.pump()
        self.assertEqual(self.states()[-1], ("takeoff", "refused"))
        self.assertIn("already in the air", self.console.records[-1]["text"])

    def test_what_is_refused_and_what_is_removed(self):
        text_of = lambda **params: self.send("when", **params)["text"]
        step = [{"name": "return_home"}]
        self.assertIn("needs metres", text_of(condition="target_nearer", steps=step))
        self.assertIn("takes no seconds", text_of(condition="target_nearer", metres=20, seconds=3, steps=step))
        self.assertIn("is one of", text_of(condition="battery_low", steps=step))
        self.assertIn("or hold alone", text_of(condition="target_seen", steps=[{"name": "set_speed"}]))
        self.assertIn("or hold alone", text_of(condition="target_seen", steps=[{"name": "hold"}, {"name": "land"}]))
        self.assertIn("step 1: height 500 m is outside", text_of(condition="target_seen", steps=[{"name": "go_to", "params": {"place": "home", "height": 500}}]))
        self.assertIn("1 to 12 steps", text_of(condition="target_seen", steps=[]))
        self.assertEqual(self.console.rules, [])
        for _ in range(self.console.limits["rules_max"]):
            self.send("when", condition="target_seen", steps=step)
        self.assertIn("at most 6 rules", text_of(condition="target_seen", steps=step))
        self.assertIn("there is no rule 9: the rules are 1, 2, 3, 4, 5, 6", self.send("remove_rule", rule=9)["text"])
        self.assertEqual(self.send("remove_rule", rule=2)["state"], "done")
        self.assertEqual([r["id"] for r in self.console.rules], [1, 3, 4, 5, 6])
        self.send("remove_rule")
        self.assertEqual(self.console.rules, [])
        self.assertIn("there are no rules", self.send("remove_rule")["text"])
        self.console.live = False                                 # a fixed mission: nothing to fly
        self.assertIn("fixed mission", text_of(condition="target_seen", steps=step))

    def test_the_agent_sets_a_rule_with_one_call_and_is_not_called_when_it_fires(self):
        self.airborne()
        model = Model(reply(call("a", "when", condition="far_from_home", metres=30,
                                 steps=[{"name": "return_home"}, {"name": "land"}])), reply(text("I will.")))
        agent = utils_console_agent.Agent(self.console, client=model, background=False)
        tool = next(t for t in agent.tools if t["name"] == "when")["input_schema"]["properties"]
        self.assertEqual(tool["condition"]["enum"], list(utils_console.CONDITIONS))
        self.assertIn("hold", tool["steps"]["items"]["properties"]["name"]["enum"])
        agent.say("if you get farther than 30 m from home, come back and land")
        self.assertEqual(self.console.rules[0]["author"], "agent")
        self.send("go_to", east=100, north=0)
        self.run_all()
        self.assertFalse(self.console.airborne)
        self.assertEqual(len(model.sent), 2)                      # the two calls of the line: none since


class ShownTests(Base):
    """What a Mission card is given, and what the architecture page (architecture.html) is made of."""

    def test_a_card_says_how_the_agent_read_the_line_before_the_tools_it_called(self):
        model = Model(reply(text("Two parts: a rule for coming home, and the flight out."),
                            call("a", "when", condition="far_from_home", metres=30, steps=[{"name": "return_home"}]),
                            call("b", "go_to", east=100, north=0)), reply(text("Sent.")))
        agent = utils_console_agent.Agent(self.console, client=model, background=False)
        agent.say("fly 100 m east, but come back if you get farther than 30 m")
        self.run_all()
        card = utils_console_mission.cards(self.console, agent)["cards"][0]
        self.assertEqual(card["reason"], ["Two parts: a rule for coming home, and the flight out."])
        self.assertEqual(card["answer"]["words"], ["Sent."])
        self.assertEqual([(c["tool"], c["kind"]) for c in card["calls"]], [("when", "set"), ("go_to", "flight")])
        model = Model(reply(text("Let me look."), call("c", "read_laps")), reply(text("No laps yet.")))
        agent = utils_console_agent.Agent(self.console, client=model, background=False)
        agent.say("any laps?")
        card = utils_console_mission.cards(self.console, agent)["cards"][-1]
        self.assertEqual((card["reason"], card["read_tools"], card["answer"]["words"]), ([], ["read_laps"], ["Let me look.", "No laps yet."]))

    def test_every_entry_the_console_serves_is_in_its_list_of_entries(self):
        try:
            from flask import Flask
        except ImportError as error:
            self.skipTest(str(error))
        app = Flask(__name__)
        utils_console.install(app, self.console, None)
        served = {(rule.rule, method) for rule in app.url_map.iter_rules() if rule.rule.startswith(("/api/console", "/console"))
                  for method in rule.methods - {"HEAD", "OPTIONS"}}
        listed = {(path, method) for path, (method, _) in utils_console.API.items()}
        self.assertEqual(served, listed - {("/api/console/new_session", "POST")})      # that one is console_demo.py's

    def test_the_architecture_page_is_made_of_the_catalog_as_it_is_now(self):
        import console_architecture
        named = [tool for _, _, tools in console_architecture.TOPICS for tool, _, _ in tools]
        self.assertEqual(sorted(named), sorted(entry["name"] for entry in utils_console.catalog()))      # each tool once
        self.assertEqual(console_architecture.PAGE.read_text(encoding="utf-8"), console_architecture.build(),
                         "the catalog changed: cd src && python console_architecture.py")


if __name__ == "__main__":
    unittest.main()
