"""The console's flights to points, its places and its plans, on a simulated experiment (fake_experiment.py): no PX4,
no OpenGL, no model.

    cd src && python -m unittest discover -s tests -v
"""
import json
import os
import sys
import tempfile
import threading
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import utils_console
from fake_experiment import FakeExperiment


def make(target=(300.0, 300.0, 12.0)):
    """A console in the air's rules, the target standing far away unless a test puts it somewhere."""
    experiment = FakeExperiment()
    console = experiment.Console = utils_console.Console(experiment)
    console.live = experiment.console_mode = True
    if target is not None:                               # a target that stands still where the test needs it
        experiment.Controller_Target.PID.config.v_max = 0.0
        experiment.target_current = list(target)
        frame = experiment.frame

        def still():
            frame()
            experiment.target_current = list(target)
        experiment.frame = still
    return experiment, console


class Base(unittest.TestCase):
    def setUp(self):
        self.experiment, self.console = make()

    def run_all(self):
        while self.console.step():
            pass

    def at(self):
        return [round(v) for v in self.experiment.position]


class PointTests(Base):
    def test_go_to_a_place_takes_off_by_itself_and_holds_there(self):
        record = self.console.command("go_to", {"place": "B"})
        self.assertEqual((record["state"], record["says"]), ("waiting", "flies to B"))
        self.run_all()
        self.assertEqual(self.console.records[0]["state"], "done")
        self.assertEqual(self.at(), [60, 60, 60])
        self.assertEqual(self.experiment.calls[0], "takeoff")
        self.assertEqual(self.console.read_state()["doing"], "holding")

    def test_a_point_beside_a_place_and_a_point_by_metres_are_computed_here(self):
        self.console.command("go_to", {"place": "a", "bearing": 0, "distance": 20, "height": 15})      # a: as A
        self.run_all()
        self.assertEqual(self.at(), [60, 20, 15])
        self.console.command("go_to", {"east": -30, "north": 40})
        self.run_all()
        self.assertEqual(self.at(), [-30, 40, 15])                   # no height: the drone's own
        self.console.command("go_to", {"place": "home"})
        self.run_all()
        self.assertEqual(self.at(), [0, 0, 15])

    def test_move_is_by_the_nose_by_the_compass_or_up_and_down(self):
        self.console.command("takeoff")
        self.run_all()
        self.experiment.yaws.append(0.0)                             # the nose to the east
        self.assertEqual(self.console.command("move", {"direction": "forward", "distance": 30})["says"],
                         "moves 30 m forward, course 90 deg")
        self.run_all()
        self.assertEqual(self.at(), [30, 0, 60])
        self.console.command("move", {"direction": "north", "distance": 20})
        self.console.command("move", {"direction": "up", "distance": 5, "then": True})
        self.run_all()
        self.assertEqual(self.at(), [30, 20, 65])

    def test_what_a_point_cannot_be(self):
        text = lambda name, **params: self.console.command(name, params)["text"]
        self.assertIn("there is no place Z", text("go_to", place="Z"))
        self.assertIn("needs a place, or both east and north", text("go_to", east=10))
        self.assertIn("a place alone", text("go_to", place="A", bearing=90))
        self.assertIn("a place alone", text("go_to", place="A", east=1, north=1))
        self.assertIn("is one of", text("move", direction="sideways", distance=5))
        self.assertIn("outside 1 to 400 m", text("move", direction="north", distance=0.2))
        self.assertIn("outside 5 to 120 m", text("go_to", place="A", height=200))
        far = self.console.command("go_to", {"east": 600, "north": 0})
        self.assertIn("the area ends at 400 m", far["text"])
        self.assertEqual(far["instead"], {"east": 400.0, "north": 0.0})
        self.assertEqual(self.console.queue, [])
        self.assertEqual(self.experiment.calls, [])

    def test_a_flight_that_would_pass_near_the_target_is_refused_unless_it_only_leaves(self):
        experiment, console = make(target=(30.0, 5.0, 12.0))
        through = console.command("go_to", {"place": "A"})           # the straight flight passes 5 m from the target
        self.assertEqual(through["state"], "refused")
        self.assertIn("passes 5 m from the target: the drone keeps 15 m from it", through["text"])
        self.assertEqual(console.command("go_to", {"east": 30, "north": 12})["state"], "refused")       # ends beside it
        experiment.position = [28.0, 5.0, 10.0]                      # already 2 m from it: a flight away is taken
        self.assertEqual(console.command("move", {"direction": "west", "distance": 40})["state"], "waiting")

    def test_a_flight_holds_when_the_target_comes_near_on_the_way(self):
        experiment, console = make(target=None)
        experiment.Controller_Target.PID.config.v_max = 0.0
        experiment.target_current = [300.0, 300.0, 12.0]
        frame = experiment.frame

        def target_arrives():                                        # it appears ahead of the drone on its way
            frame()
            experiment.target_current = [40.0, 0.0, 12.0] if experiment.position[0] > 10 else [300.0, 300.0, 12.0]
        experiment.frame = target_arrives
        console.command("go_to", {"place": "A"})
        while console.step():
            pass
        record = console.records[0]
        self.assertEqual(record["state"], "ended")
        self.assertIn("the drone keeps 15 m from the target", record["result"])
        self.assertLess(experiment.position[0], 26)                  # it held: 15 m short of the target at the least
        self.assertIn("stop_all", experiment.calls)


class PlaceTests(Base):
    def test_places_are_named_moved_renamed_and_removed_at_once(self):
        names = lambda: [p["name"] for p in self.console.read_state()["places"]]
        self.assertEqual(names(), ["home", "A", "B", "C"])
        added = self.console.command("add_place", {"name": "Tower", "east": 100, "north": -50})
        self.assertEqual((added["state"], added["result"]), ("done", "Place Tower: 100 m east, -50 m north"))
        self.assertIn("moved", self.console.command("add_place", {"name": "A", "east": 70, "north": 0})["result"])
        self.console.command("rename_place", {"name": "Tower", "to": "Mast"})
        self.console.command("remove_place", {"name": "C"})
        self.assertEqual(names(), ["home", "A", "B", "Mast"])
        self.console.command("go_to", {"place": "Mast"})             # named a moment ago, flown to now
        self.run_all()
        self.assertEqual(self.at(), [100, -50, 60])

    def test_what_a_place_cannot_be(self):
        text = lambda command, **params: self.console.command(command, params)["text"]
        self.assertIn("home is the start point", text("add_place", name="Home", east=1, north=1))
        self.assertIn("home is the start point", text("remove_place", name="home"))
        self.assertIn("outside the area", text("add_place", name="Far", east=900, north=0))
        self.assertIn("there is no place Q", text("remove_place", name="Q"))
        self.assertIn("there is a place B already", text("rename_place", name="A", to="B"))
        self.assertIn("1 to 24 characters", text("add_place", name=" ", east=1, north=1))

    def test_the_places_are_kept_in_their_file_and_never_written_without_one(self):
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "places.json")
            console = utils_console.Console(FakeExperiment(), places_file=path)
            console.command("add_place", {"name": "Tower", "east": 100, "north": -50})
            with open(path, encoding="utf-8") as f:
                self.assertEqual([p["name"] for p in json.load(f)], ["A", "B", "C", "Tower"])
            again = utils_console.Console(FakeExperiment(), places_file=path)
            self.assertEqual(again.places["Tower"], [100.0, -50.0])
        self.assertIsNone(self.console.places_file)                  # a console made without a file writes none


class PlanTests(Base):
    PLAN = [{"name": "go_to", "params": {"place": "A"}},
            {"name": "move", "params": {"direction": "north", "distance": 40}},
            {"name": "return_home"},
            {"name": "land"}]

    def test_a_plan_is_checked_whole_and_flown_step_by_step(self):
        record = self.console.command("create_plan", {"steps": self.PLAN})
        self.assertEqual(record["state"], "waiting")
        self.assertEqual(record["text"], "create_plan(4 steps)")
        self.assertEqual(record["steps"], ["go_to(place=A): flies to A", "move(direction=north, distance=40): moves "
                                           "40 m north, course 0 deg", "return_home()", "land()"])
        self.assertEqual(self.experiment.calls, [])                  # checked, nothing flown yet
        self.run_all()
        record = self.console.records[0]
        self.assertEqual((record["state"], record["result"]), ("done", "4 steps flown"))
        self.assertEqual([s["state"] for s in record["plan"]], ["done"] * 4)
        self.assertEqual([c for c in self.experiment.calls if c.startswith(("takeoff", "fly"))],
                         ["takeoff", "fly_to_point(60, 0, 60)", "fly_to_point(60, 40, 60)", "fly_home", "fly_land"])
        self.assertFalse(self.console.airborne)
        self.assertEqual(len(self.console.records), 1)               # the steps are the plan's, not commands of their own

    def test_in_a_plan_forward_and_right_are_by_the_nose_as_it_is_when_the_plan_is_sent(self):
        self.console.command("takeoff")
        self.run_all()
        self.experiment.yaws.append(0.0)                             # the nose to the east
        square = [{"name": "move", "params": {"direction": d, "distance": 20}} for d in ("forward", "right", "back", "left")]
        self.console.command("create_plan", {"steps": square})
        self.run_all()
        self.assertEqual([c for c in self.experiment.calls if c.startswith("fly_to")],
                         ["fly_to_point(20, 0, 60)", "fly_to_point(20, -20, 60)", "fly_to_point(0, -20, 60)",
                          "fly_to_point(0, 0, 60)"])                 # a square: it ends where it began

    def test_a_repeat_is_written_out_and_each_step_knows_its_lap(self):
        there_and_back = [{"name": "repeat", "params": {"times": 3, "steps": [
            {"name": "go_to", "params": {"place": "A"}}, {"name": "go_to", "params": {"place": "home"}}]}},
            {"name": "land"}]
        record = self.console.command("create_plan", {"steps": there_and_back})
        self.assertEqual((len(record["steps"]), record["text"]), (7, "create_plan(7 steps)"))
        self.run_all()
        plan = self.console.records[0]["plan"]
        self.assertEqual([s["lap"] for s in plan], [[1, 3], [1, 3], [2, 3], [2, 3], [3, 3], [3, 3], None])
        self.assertEqual({s["state"] for s in plan}, {"done"})

    def test_a_plan_with_a_step_the_rules_refuse_is_refused_whole(self):
        text = lambda steps: self.console.command("create_plan", {"steps": steps})["text"]
        self.assertIn("step 2: there is no place Z", text([{"name": "takeoff"}, {"name": "go_to", "params": {"place": "Z"}}]))
        self.assertIn("step 2: the drone is in the air by then", text([{"name": "go_to", "params": {"place": "A"}}, {"name": "takeoff"}]))
        self.assertIn("step 1: the drone is on the ground by then", text([{"name": "land"}]))
        self.assertIn("step 1: a step is {name, params}", text([{"name": "end_session"}]))
        self.assertIn("step 1: go_to takes no then", text([{"name": "go_to", "params": {"place": "A", "then": True}}]))
        self.assertIn("step 2 (lap 1 of 2): radius 900 m is outside", text([{"name": "repeat", "params": {"times": 2, "steps": [
            {"name": "go_to", "params": {"place": "A"}}, {"name": "fly_circuit", "params": {"name": "square", "radius": 900}}]}}]))
        self.assertIn("repeat takes {times, steps}", text([{"name": "repeat", "params": {"times": 50, "steps": [{"name": "land"}]}}]))
        self.assertIn("a plan has 1 to 12 steps", text([{"name": "go_to", "params": {"place": "A"}}] * 13))
        self.assertIn("a plan flies at most 40", text([{"name": "repeat", "params": {"times": 10, "steps": [
            {"name": "go_to", "params": {"place": "A"}}] * 5}}]))
        self.assertIn("a plan has 1 to 12 steps", text([]))
        self.assertEqual(self.console.queue, [])
        self.assertEqual(self.experiment.calls, [])

    def test_a_plan_follows_the_target_between_flights_to_points(self):
        experiment, console = make(target=(150.0, 0.0, 12.0))
        console.command("create_plan", {"steps": [{"name": "go_to", "params": {"place": "A"}}, {"name": "follow"},
                                                  {"name": "move", "params": {"direction": "back", "distance": 20}},
                                                  {"name": "return_home"}, {"name": "land"}]})
        self.assertIn("from where it then is", console.records[0]["plan"][2]["text"])      # after a follow: not known
        while console.step():
            pass
        record = console.records[0]
        self.assertEqual((record["state"], [s["state"] for s in record["plan"]]), ("done", ["done"] * 5))
        self.assertEqual(record["plan"][1]["result"], "the target was held at the follow distance")
        self.assertIsNone(experiment.MissionPlanner2D.mode)          # settled after the follow

    def test_a_step_that_ends_short_of_its_goal_ends_the_plan(self):
        experiment, console = make(target=(150.0, 0.0, 12.0))
        inner = experiment.MissionManager.cycle_fly_follow

        def lost():                                                  # the target is lost in the follow
            experiment.MissionPlanner2D.mission_failed = True
        experiment.MissionManager.cycle_fly_follow = lost
        console.command("create_plan", {"steps": [{"name": "follow"}, {"name": "return_home"}, {"name": "land"}]})
        while console.step():
            pass
        record = console.records[0]
        self.assertEqual(record["state"], "ended")
        self.assertEqual(record["result"], "step 1 of 3 ended: the target is lost")
        self.assertEqual([s["state"] for s in record["plan"]], ["ended", "not flown", "not flown"])
        self.assertTrue(console.airborne)                            # it holds where the plan ended: nothing is resumed
        self.assertEqual(console.read_state()["doing"], "holding")
        self.assertNotIn("fly_land", experiment.calls)

    def test_a_step_is_checked_again_from_where_the_drone_is_when_its_turn_comes(self):
        experiment, console = make(target=None)
        experiment.Controller_Target.PID.config.v_max = 0.0
        experiment.target_current = [300.0, 300.0, 12.0]
        frame = experiment.frame

        def target_moves_to_b():                                     # while the drone flies to A the target comes to B
            frame()
            experiment.target_current = [60.0, 60.0, 12.0] if experiment.position[0] > 30 else [300.0, 300.0, 12.0]
        experiment.frame = target_moves_to_b
        console.command("create_plan", {"steps": [{"name": "go_to", "params": {"place": "A"}},
                                                  {"name": "go_to", "params": {"place": "B"}}, {"name": "land"}]})
        while console.step():
            pass
        plan = console.records[0]["plan"]
        self.assertEqual([s["state"] for s in plan], ["done", "refused", "not flown"])
        self.assertIn("the drone keeps 15 m from it", plan[1]["note"])
        self.assertEqual(console.records[0]["state"], "ended")

    def test_hold_stops_a_plan_at_its_step_and_the_rest_is_not_flown(self):
        self.console.command("create_plan", {"steps": self.PLAN})
        frames, inner = {"n": 0}, self.experiment.frame

        def frame():
            inner()
            frames["n"] += 1
            if self.experiment.position[0] > 30 and "held" not in frames:      # on the way to A
                frames["held"] = True
                threading.Thread(target=self.console.command, args=("hold",)).start()
        self.experiment.frame = frame
        self.run_all()
        record = self.console.records[0]
        self.assertEqual(record["state"], "stopped")
        self.assertEqual([s["state"] for s in record["plan"]], ["stopped", "not flown", "not flown", "not flown"])
        self.assertTrue(self.console.airborne)
        self.assertFalse(self.experiment.interrupt)
        self.assertNotIn("fly_home", self.experiment.calls)

    def test_a_new_flight_replaces_a_plan_and_a_plan_may_wait_for_its_turn(self):
        self.console.command("takeoff")
        self.console.command("create_plan", {"steps": self.PLAN, "then": True})
        self.assertEqual(self.console.command("takeoff", {"then": True})["state"], "waiting")      # the plan lands
        self.assertEqual(self.console.command("go_to", {"place": "C"})["state"], "waiting")         # replaces them all
        plan = self.console.records[1]
        self.assertEqual((plan["state"], {s["state"] for s in plan["plan"]}), ("replaced", {"not flown"}))
        self.assertEqual([r["name"] for r in self.console.queue], ["go_to"])

    def test_the_state_tells_which_step_a_plan_is_at(self):
        self.console.command("create_plan", {"steps": self.PLAN})
        seen, inner = [], self.experiment.frame

        def frame():
            inner()
            if not seen and self.experiment.position[1] > 20:        # on the second step
                seen.append(self.console.read_state())
        self.experiment.frame = frame
        self.run_all()
        self.assertEqual(seen[0]["doing"], "flying a plan")
        self.assertEqual(seen[0]["flying"]["plan"], {"steps": 4, "at_step": 2, "left": ["return_home()", "land()"]})

    def test_check_tells_a_plan_without_sending_it(self):
        verdict = self.console.check("create_plan", {"steps": self.PLAN})
        self.assertTrue(verdict["ok"])
        self.assertEqual(len(verdict["steps"]), 4)
        self.assertEqual((self.console.records, self.console.queue), ([], []))


if __name__ == "__main__":
    unittest.main()
