"""Following at a distance: the controller's distance axis and the lap's two rules. No PX4, no OpenGL.

    cd src && python -m unittest discover -s tests -v

The drone keeps the target in the frame from config.follow_distance_m. Nearer than that it backs away; nearer than
config.follow_min_distance_m it only backs away, at full speed, and the lap fails. A lap counts when the target has
been kept between the minimum and the maximum for config.follow_hold_s without a break.
"""
import os
import sys
import unittest
from types import SimpleNamespace
from unittest import mock

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, SRC)
sys.path.insert(0, os.path.join(os.path.dirname(SRC), "tools"))

import utils_PID_05_follow

try:
    import utils_planner_mission_2d
except ImportError as error:                  # the planner draws its reports with the tools' plotting libraries
    utils_planner_mission_2d, WHY = None, str(error)

W, H = 640, 480
K = 900.0                                     # the target's diagonal in the frame (px) x its distance (m)


def config(**more):
    return SimpleNamespace(**dict(dict(
        SITL_W=W, SITL_H=H, v_max=7.5, v_rpm_max=6.0, tol_reach_dist_meters=3.0, follow_distance_m=30.0,
        follow_min_distance_m=15.0, follow_max_distance_m=60.0, follow_hold_s=30.0, target_diag_px_m=K, do_party=True,
        folder_out="./", tuner_period=100), **more))


def params():
    return SimpleNamespace(
        alpha_filter=0.15, alpha_filter_fwd=0.22,
        PID_tol_hor=0.02, PID_kp_hor=1.2, PID_kd_hor=0.1, PID_ki_hor=0.0, max_d_hor=3.0,
        PID_tol_ver=0.02, PID_kp_ver=1.2, PID_kd_ver=0.39, PID_ki_ver=0.0, max_d_ver=1.5,
        PID_tol_fwd=0.02, PID_kp_fwd=2.0, PID_kd_fwd=0.05, PID_ki_fwd=0.0, max_d_fwd=4.0,
        cmd_hor_prev=0.0, cmd_ver_prev=0.0, cmd_fwd_prev=0.0, diag_filtered=0.0,
        error_ver_filtered=0.0, error_fwd_filtered=0.0, error_hor_filtered=0.0,
        error_fwd_prev=0.0, error_hor_prev=0.0, error_ver_prev=0.0,
        integral_hor=0.0, integral_ver=0.0, integral_fwd=0.0,
        integral_max_hor=0.3, integral_max_ver=0.3, integral_max_fwd=0.15, party=False)


def roi(distance_m):
    """The target in the middle of the frame (where the controller aims it), as large as it is from distance_m."""
    side = K / distance_m / 2 ** 0.5
    cx, cy = W / 2, H * 4 / 10
    return [cx - side / 2, cy - side / 2, cx + side / 2, cy + side / 2]


def settle(pid, distance_m, frames=200, dt=0.05):
    """The forward command after the target has been seen at one distance for a while."""
    clock = [1000.0]
    with mock.patch.object(utils_PID_05_follow.time, "time", lambda: clock[0]):
        for _ in range(frames):
            clock[0] += dt
            cmd_fwd = pid.evaluate_cmds(roi(distance_m))[2]
    return float(cmd_fwd)


class DistanceAxisTests(unittest.TestCase):
    def setUp(self):
        self.pid = utils_PID_05_follow.PID_Follow(config(), params())

    def test_the_size_in_the_frame_is_read_as_metres(self):
        for distance in (15.0, 30.0, 60.0, 120.0):
            self.assertAlmostEqual(self.pid.distance_by_size(roi(distance)), distance, places=3)

    def test_beyond_the_follow_distance_the_drone_flies_forward(self):
        self.assertGreater(settle(self.pid, 120.0), 0.5)
        self.assertGreater(settle(utils_PID_05_follow.PID_Follow(config(), params()), 45.0), 0.0)

    def test_at_the_follow_distance_the_drone_neither_comes_nearer_nor_leaves(self):
        self.assertAlmostEqual(settle(self.pid, 30.0), 0.0, places=6)

    def test_nearer_than_the_follow_distance_the_drone_backs_away(self):
        self.assertLess(settle(self.pid, 22.0), 0.0)

    def test_at_the_minimum_distance_the_drone_backs_away_at_full_speed_at_once(self):
        far = settle(self.pid, 120.0)                       # it was flying forward, fast
        self.assertGreater(far, 0.5)
        clock = [5000.0]
        with mock.patch.object(utils_PID_05_follow.time, "time", lambda: clock[0]):
            clock[0] += 0.05
            cmd_fwd = self.pid.evaluate_cmds(roi(14.0))[2]  # one frame nearer than the minimum: no filter, no ramp
        self.assertEqual(cmd_fwd, -1.0)
        velocity, _ = self.pid.evaluate_velocity_from_commands(0.0, 0.0, 7.5, 6.0, 0.0, 0.0, cmd_fwd)
        self.assertAlmostEqual(float(velocity[0]), -7.5)    # the nose looks along x: the drone flies back along it

    def test_the_command_never_asks_for_more_than_the_top_speed(self):
        for distance in (5.0, 15.0, 30.0, 300.0):
            cmd_fwd = settle(utils_PID_05_follow.PID_Follow(config(), params()), distance)
            self.assertTrue(-1.0 <= cmd_fwd <= 1.0, (distance, cmd_fwd))

    def test_distances_out_of_order_are_refused(self):
        with self.assertRaises(ValueError):
            utils_PID_05_follow.PID_Follow(config(follow_min_distance_m=40.0), params())
        with self.assertRaises(ValueError):
            utils_PID_05_follow.PID_Follow(config(follow_min_distance_m=0.0), params())


@unittest.skipIf(utils_planner_mission_2d is None, "the planner's plotting libraries are not installed here")
class LapRulesTests(unittest.TestCase):
    def setUp(self):
        self.planner = utils_planner_mission_2d.MissionPlanner(Controller=None, config=config(), pid_params=params())
        self.planner.start_lap()

    def test_a_lap_counts_after_the_hold_time_inside_the_band_without_a_break(self):
        planner = self.planner
        self.assertEqual(planner.update_hold(35.0, now=0.0), 0.0)
        self.assertAlmostEqual(planner.update_hold(28.0, now=15.0), 0.5)
        self.assertFalse(planner.party)
        self.assertEqual(planner.update_hold(31.0, now=30.0), 1.0)
        self.assertTrue(planner.party)
        self.assertFalse(planner.mission_failed)

    def test_leaving_the_band_starts_the_hold_again(self):
        planner = self.planner
        planner.update_hold(35.0, now=0.0)
        planner.update_hold(35.0, now=29.0)
        self.assertEqual(planner.update_hold(80.0, now=29.5), 0.0)      # beyond the maximum
        planner.update_hold(35.0, now=30.0)
        self.assertFalse(planner.party)
        planner.update_hold(35.0, now=59.9)
        self.assertFalse(planner.party)
        planner.update_hold(35.0, now=60.0)
        self.assertTrue(planner.party)

    def test_nearer_than_the_minimum_fails_the_lap_and_says_why(self):
        planner = self.planner
        planner.update_hold(35.0, now=0.0)
        planner.update_hold(14.9, now=29.0)
        self.assertTrue(planner.too_close and planner.mission_failed)
        self.assertFalse(planner.party)
        self.assertIn("too close", planner.get_diag_msg())
        planner.update_hold(35.0, now=100.0)                # a failed lap is not turned into a held one
        planner.update_hold(35.0, now=200.0)
        self.assertTrue(planner.mission_failed)

    def test_a_new_lap_starts_clean(self):
        planner = self.planner
        planner.update_hold(10.0, now=0.0)
        planner.start_lap()
        self.assertFalse(planner.too_close or planner.mission_failed or planner.party)
        self.assertEqual(planner.hold_rate, 0.0)


if __name__ == "__main__":
    unittest.main()
