"""A stand-in for utils_experiment_ops.Experimentor: the surface the operator console touches, with a point-mass
drone and target instead of PX4 and OpenGL. For the console's tests and for console_demo.py (the page without Docker).
It proves the console's rules and the dialogue, not the flight: the real loops live in utils_missions.py.
"""
import math
import time
from types import SimpleNamespace

DT = 0.05                # seconds of simulated time a frame


class FakeExperiment:
    def __init__(self, realtime=False):
        self.realtime = realtime              # True: a frame takes DT of the wall clock (the demo)
        self.config = SimpleNamespace(v_max=7.5, cam_pitch_deg=0, fov_deg=50, circuit_target="clover",
                                      follow_distance_m=30.0, follow_min_distance_m=15.0, follow_max_distance_m=60.0,
                                      follow_hold_s=1.0, tol_reach_dist_meters=3.0)
        self.pid_params = None                # point masses: no follow controller, so no gains to tune
        self.position, self.yaws = [0.0, 0.0, 0.0], [0.0]
        self.target_current, self.target_angle = [100.0, 120.0, 12.0], 0.0
        self.ROI, self.ROIs = None, []
        self.interrupt = self.console_mode = self.should_be_closed = self.do_follow_me = False
        self.folder_output_current_experiment = None
        self.calls = []                       # what the console asked of the experiment, in order
        self.frames = 0
        self.UI = None
        self.HB = SimpleNamespace(do_heartbeat=lambda: None)
        self.Grabber_SITL = SimpleNamespace(cam_pitch_deg=0)
        self.queue = []                       # the points the flight controller still has to fly
        self.Controller = SimpleNamespace(update_config=lambda config: self.calls.append("controller.update_config"),
                                          get_mission_state=lambda: {"queue_positions": len(self.queue)})
        target_config = SimpleNamespace(v_max=3.0)
        self.Controller_Target = SimpleNamespace(PID=SimpleNamespace(config=target_config),
                                                 update_config=lambda config: self.calls.append("target.update_config"))
        self.PathPlanner = SimpleNamespace(stop=lambda: self.calls.append("path.stop"))
        self.MissionPlanner2D = SimpleNamespace(mode=None, party=False, mission_failed=False, too_close=False,
                                                PID=SimpleNamespace(current_lap_id=0, update_config=lambda config: None),
                                                start_lap=self._start_lap,
                                                update_config=lambda config: None, deactivate=self._deactivate)
        self.MissionManager = FakeMissions(self)

    def _start_lap(self):
        planner = self.MissionPlanner2D
        planner.party = planner.mission_failed = planner.too_close = False

    def _deactivate(self):
        self.MissionPlanner2D.mode = None
        self.calls.append("planner.deactivate")

    def process_key(self, key):
        self.Console.pump()

    def target_z(self):                                     # the console sets it (its target_height_m)
        return getattr(self.config, "SITL_target_Z", 12.0)

    def reset_target(self, target_xyz=None, rotate_deg=0.0):
        self.calls.append(f"reset_target({self.config.circuit_target})")
        self.target_current = list(target_xyz) if target_xyz is not None else [100.0, 120.0, self.target_z()]
        # put somewhere (a lap's start): it stands there, so a lap ends; at its own start it flies its circle again
        self.target_angle, self.target_velocity = 0.0, None if target_xyz is None else [0.0, 0.0]

    def steer_target(self, velocity_xy):                    # by hand: this velocity (east, north) instead of its circle
        self.calls.append(f"steer_target({velocity_xy[0]:g}, {velocity_xy[1]:g})")
        self.target_velocity = list(velocity_xy)

    # the simulated world: one frame
    def frame(self):
        self.frames += 1
        if self.realtime:
            time.sleep(DT)
        speed, was = self.Controller_Target.PID.config.v_max, self.target_current
        self.target_angle += speed * DT / 120.0             # the target flies a circle of 120 m
        self.target_current = [100.0 + 120.0 * math.sin(self.target_angle), 120.0 * math.cos(self.target_angle), self.target_z()]
        if getattr(self, "target_velocity", None) is not None:
            self.target_current = [was[0] + self.target_velocity[0] * DT, was[1] + self.target_velocity[1] * DT, was[2]]
        east, north = self.target_current[0] - self.position[0], self.target_current[1] - self.position[1]
        off = math.atan2(north, east) - self.yaws[-1]
        seen = self.position[2] > 1.0 and abs(math.atan2(math.sin(off), math.cos(off))) < math.radians(self.config.fov_deg / 2)
        self.ROI = [300, 220, 340, 260] if seen else None
        if self.frames > 2_000_000:
            raise RuntimeError("the simulated flight does not end")

    def fly_to(self, point, speed):
        """One frame towards a point; True when it is reached."""
        delta = [point[i] - self.position[i] for i in range(3)]
        left = math.sqrt(sum(d * d for d in delta))
        if math.hypot(delta[0], delta[1]) > 0.5:
            self.yaws.append(math.atan2(delta[1], delta[0]))
        step = speed * DT
        if left <= step:
            self.position = [float(v) for v in point]
            return True
        self.position = [self.position[i] + delta[i] / left * step for i in range(3)]
        return False


class FakeMissions:
    def __init__(self, parent):
        self.parent, self.last_image = parent, None

    def grab_and_process(self, time_idle=None):
        self.parent.frame()

    def ensure_mission_ready(self):                         # not interrupted, as the real takeoff
        P = self.parent
        P.calls.append("takeoff")
        console = getattr(P, "Console", None)             # as high as the console's takeoff: nothing is left for it to climb
        top = [P.position[0], P.position[1], float(console.cfg["defaults"]["takeoff_height_m"]) if console else 10.0]
        while not P.fly_to(top, 3.0):
            self.grab_and_process()
        return True

    def stop_all(self):
        self.parent.calls.append("stop_all")
        self.parent.queue = []

    def fly_laps(self, n_teleport_cycles=0, final_lap=True):
        P = self.parent
        P.calls.append(f"fly_laps({n_teleport_cycles}, final_lap={final_lap})")
        P.do_follow_me = True
        n = n_teleport_cycles
        while n >= (0 if final_lap else 1) and not P.should_be_closed and not P.interrupt:
            if n > 0:
                yaw = P.yaws[-1]
                P.reset_target((P.position[0] + 60 * math.cos(yaw), P.position[1] + 60 * math.sin(yaw), P.target_z()))
                P.MissionPlanner2D.PID.current_lap_id = 1 + n_teleport_cycles - n
                P.MissionPlanner2D.start_lap()
            self.cycle_fly_follow()
            P.Console.lap_end()
            n -= 1

    def fly_find(self, max_duration=40.0):                  # turns in place until the target is in the frame
        P = self.parent
        P.calls.append("fly_find")
        frames, seen = int(max_duration / DT), 0
        while frames > 0 and seen < 6 and not P.interrupt and not P.should_be_closed:
            frames -= 1
            self.grab_and_process()
            P.process_key(None)
            seen = seen + 1 if P.ROI is not None else 0
            if P.ROI is None:
                P.yaws.append(P.yaws[-1] + math.radians(36.0) * DT)
        return seen >= 6

    def cycle_fly_follow(self):
        P, planner = self.parent, self.parent.MissionPlanner2D
        planner.mode = "follow_target_air"
        fixed = list(P.target_current)                      # a lap's target stands still: the laps end
        held = 0                                            # frames at the follow distance, in a row
        while not planner.mission_failed and not planner.party and not P.should_be_closed and not P.interrupt:
            self.grab_and_process()
            P.process_key(None)
            aim = fixed if P.MissionPlanner2D.PID.current_lap_id else P.target_current
            away = math.dist(aim, P.position)
            if away < P.config.follow_min_distance_m:       # as the real planner: nearer than the minimum fails
                planner.too_close = planner.mission_failed = True
                continue
            if away > P.config.follow_distance_m:           # come to the follow distance, never to the target
                step = min(P.config.v_max * DT, away - P.config.follow_distance_m)
                P.yaws.append(math.atan2(aim[1] - P.position[1], aim[0] - P.position[0]))
                P.position = [P.position[i] + (aim[i] - P.position[i]) / away * step for i in range(3)]
                away -= step
            held = held + 1 if away <= P.config.follow_distance_m + 5.0 else 0
            planner.party = held >= P.config.follow_hold_s / DT       # the real planner counts seconds too

    def set_mission_by_name(self, mission_name, R, n_laps, dynamic_orientation=False, orientation_bias_deg=90, Z=None):
        P = self.parent
        P.calls.append(f"set_mission_by_name({mission_name}, R={R:g}, n_laps={n_laps})")
        corners = {"triangle": 3, "square": 4, "rect": 4, "star": 5, "hexagon": 6}.get(mission_name, 8)
        x, y, z = P.position
        ring = [[x + R * math.cos(2 * math.pi * k / corners) - R, y + R * math.sin(2 * math.pi * k / corners), z]
                for k in range(corners + 1)]
        P.queue = ring * n_laps
        return len(P.queue)

    def cycle_fly_circuit(self):
        P = self.parent
        while not P.should_be_closed and not P.interrupt and P.queue:
            self.grab_and_process()
            P.process_key(None)
            if P.fly_to(P.queue[0], P.config.v_max):
                P.queue.pop(0)

    def fly_to_point(self, point, max_duration=30.0, stop=None):
        P = self.parent
        P.calls.append("fly_to_point(%.0f, %.0f, %.0f)" % tuple(point))
        frames = int(max_duration / DT)
        while frames > 0 and not P.interrupt and not (stop is not None and stop()):
            frames -= 1
            self.grab_and_process()
            P.process_key(None)
            if P.fly_to([float(v) for v in point], P.config.v_max):
                break

    def fly_home(self):
        P = self.parent
        P.calls.append("fly_home")
        while not P.interrupt and not P.fly_to([0.0, 0.0, P.position[2]], P.config.v_max):
            self.grab_and_process()

    def fly_land(self):                                     # not interrupted, as the real landing
        P = self.parent
        P.calls.append("fly_land")
        while not P.fly_to([P.position[0], P.position[1], 0.0], 1.5):
            self.grab_and_process()
        if not P.console_mode:
            P.should_be_closed = True
