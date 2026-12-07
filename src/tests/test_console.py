"""The operator console's rules, on a simulated experiment (fake_experiment.py): no PX4, no OpenGL, no model.

    cd src && python -m unittest discover -s tests -v
"""
import os
import sys
import threading
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import utils_console
from fake_experiment import FakeExperiment


def make(live=True):
    experiment = FakeExperiment()
    console = experiment.Console = utils_console.Console(experiment)
    console.live = experiment.console_mode = live
    return experiment, console


class RulesTests(unittest.TestCase):
    def setUp(self):
        self.experiment, self.console = make()

    def run_all(self):
        while self.console.step():
            pass

    def test_a_flight_is_flown_by_the_experiment_thread_not_the_callers(self):
        record = self.console.command("takeoff")
        self.assertEqual(record["state"], "waiting")
        self.assertEqual(self.experiment.calls, [])
        self.run_all()
        self.assertEqual(self.console.records[0]["state"], "done")
        self.assertTrue(self.console.airborne)
        self.assertEqual(self.experiment.calls[0], "takeoff")

    def test_follow_takes_off_by_itself_and_ends_with_the_drone_holding(self):
        self.console.command("follow")
        self.run_all()
        record = self.console.records[0]
        self.assertEqual((record["state"], record["result"]), ("done", "the target was held at the follow distance"))
        self.assertEqual(self.experiment.calls[:2], ["takeoff", "fly_laps(0, final_lap=True)"])
        self.assertIn("stop_all", self.experiment.calls)            # settled: nothing is left active
        self.assertIsNone(self.experiment.MissionPlanner2D.mode)
        self.assertEqual(self.console.read_state()["doing"], "holding")

    def test_a_new_flight_replaces_the_waiting_ones_unless_it_is_sent_with_then(self):
        self.console.command("fly_circuit", {"name": "square", "radius": 20})
        self.console.command("return_home", {"then": True})
        self.console.command("land", {"then": True})
        self.assertEqual([r["name"] for r in self.console.queue], ["fly_circuit", "return_home", "land"])
        self.run_all()
        self.assertEqual([r["state"] for r in self.console.records], ["done"] * 3)
        self.assertFalse(self.console.airborne)
        self.console.command("follow")
        self.console.command("takeoff")                              # no then: it replaces the follow
        self.assertEqual([r["name"] for r in self.console.queue], ["takeoff"])
        self.assertEqual(self.console.records[3]["state"], "replaced")

    def test_refusals_say_why_and_offer_the_allowed_value(self):
        fast = self.console.command("set_speed", {"speed": 50})
        self.assertEqual(fast["state"], "refused")
        self.assertEqual(fast["instead"], {"speed": 20.0})
        self.assertEqual(self.console.command("fly_circuit", {"name": "square", "radius": 1000})["instead"]["radius"], 300.0)
        self.assertIn("is one of", self.console.command("fly_circuit", {"name": "heart"})["text"])
        self.assertIn("on the ground", self.console.command("land")["text"])
        self.assertIn("needs laps", self.console.command("run_laps")["text"])
        self.assertIn("takes no", self.console.command("takeoff", {"alt": 500})["text"])
        self.assertIn("no command", self.console.command("self_destruct")["text"])
        self.assertEqual(self.experiment.calls, [])                 # nothing refused reached the experiment
        self.assertEqual(self.console.queue, [])

    def test_takeoff_is_refused_in_the_air_and_land_is_accepted_after_a_waiting_takeoff(self):
        self.console.command("takeoff")
        self.assertEqual(self.console.command("land", {"then": True})["state"], "waiting")
        self.assertEqual(self.console.command("takeoff", {"then": True})["state"], "waiting")     # after the landing
        self.run_all()
        self.assertTrue(self.console.airborne)
        self.assertEqual(self.console.command("takeoff")["state"], "refused")

    def test_hold_interrupts_the_flight_and_empties_the_queue(self):
        self.console.command("takeoff")
        self.run_all()
        self.experiment.Controller_Target.PID.config.v_max = 20.0   # a target the drone does not keep up with
        self.console.command("follow")
        self.console.command("land", {"then": True})
        frames = {"n": 0}
        inner = self.experiment.frame

        def frame():                                                 # the operator presses STOP during the follow
            inner()
            frames["n"] += 1
            if frames["n"] == 40:
                threading.Thread(target=self.console.command, args=("hold",)).start()
        self.experiment.frame = frame
        self.run_all()
        follow, land, hold = self.console.records[1:4]
        self.assertEqual((follow["state"], land["state"], hold["state"]), ("stopped", "stopped", "done"))
        self.assertTrue(self.console.airborne)
        self.assertFalse(self.experiment.interrupt)
        self.assertEqual(self.console.read_state()["doing"], "holding")
        self.assertNotIn("fly_land", self.experiment.calls)

    def test_now_commands_are_done_during_a_flight(self):
        self.console.command("fly_circuit", {"name": "hexagon", "radius": 30})
        self.console.command("set_speed", {"speed": 12})
        self.console.command("camera_pitch", {"pitch": -20})
        self.console.command("set_target_speed", {"speed": 5})
        self.console.command("reset_target", {"circuit": "eight"})
        self.run_all()
        self.assertEqual(self.experiment.config.v_max, 12.0)
        self.assertEqual((self.experiment.config.cam_pitch_deg, self.experiment.Grabber_SITL.cam_pitch_deg), (-20, -20))
        self.assertEqual(self.experiment.Controller_Target.PID.config.v_max, 5.0)
        self.assertIn("reset_target(eight)", self.experiment.calls)
        self.assertEqual([r["state"] for r in self.console.records], ["done"] * 5)

    def test_a_fixed_run_takes_no_flights_but_keeps_stop_and_the_settings(self):
        experiment, console = make(live=False)
        self.assertIn("--mission console", console.command("follow")["text"])
        self.assertEqual(console.command("follow")["state"], "refused")
        console.command("set_speed", {"speed": 9})
        console.command("hold")
        experiment.process_key(None)
        self.assertEqual(experiment.config.v_max, 9.0)
        self.assertIn("stop_all", experiment.calls)
        self.assertFalse(experiment.interrupt)                       # a fixed run's own loops are never interrupted

    def test_a_flight_that_fails_is_said_and_the_console_goes_on(self):
        def broken():
            raise RuntimeError("no link to the flight controller")
        self.experiment.MissionManager.ensure_mission_ready = broken
        self.console.command("takeoff")
        self.run_all()
        self.assertEqual(self.console.records[0]["state"], "failed")
        self.assertIn("no link", self.console.records[0]["result"])
        self.assertEqual(self.console.command("set_speed", {"speed": 5})["state"], "waiting")

    def test_end_session_lands_and_closes(self):
        self.console.command("takeoff")
        self.console.command("end_session", {"then": True})
        self.run_all()
        self.assertTrue(self.experiment.should_be_closed)
        self.assertFalse(self.console.airborne)
        self.assertEqual(self.console.command("takeoff")["state"], "refused")

    def test_read_state_is_computed_here_for_every_reader(self):
        self.experiment.position, self.experiment.yaws = [0.0, 0.0, 10.0], [0.0]      # the nose along x: east
        self.experiment.target_current = [0.0, 50.0, 10.0]                             # 50 m to the north
        state = self.console.read_state()
        self.assertEqual(state["drone"]["heading"], 90)
        self.assertEqual((state["target"]["metres"], state["target"]["bearing"]), (50.0, 0))
        self.assertEqual(state["run"], "console")
        self.assertEqual({entry["name"] for entry in utils_console.catalog()},
                         set(utils_console.COMMANDS) | set(utils_console.READS))


if __name__ == "__main__":
    unittest.main()
