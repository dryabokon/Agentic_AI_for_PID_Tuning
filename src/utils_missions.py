import os
import cv2
import datetime
import pandas as pd
import numpy
import time
from scipy.spatial.transform import Rotation
# ----------------------------------------------------------------------------------------------------------------------
import tools_draw_numpy
# ----------------------------------------------------------------------------------------------------------------------
class MissionManager():
    def __init__(self, parent):
        self.parent = parent
        self.takeoff_time_start  = None
        self.takeoff_Z_start     = None
        self.landing_time_start  = None
        self.last_image          = None
        self.define_mission_names()
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def define_mission_names(self):
        self.BACK_FORTH = 'back_forth'
        self.UP_DOWN = 'up_down'
        self.TRIANGLE = 'triangle'
        self.SQUARE = 'square'
        self.RECT = 'rect'
        self.STAR = 'star'
        self.HEXAGON = 'hexagon'
        self.EIGHT = 'eight'
        self.CLOVER = 'clover'

        self.ALL_MISSIONS = [self.BACK_FORTH, self.UP_DOWN, self.TRIANGLE, self.SQUARE, self.RECT, self.STAR, self.HEXAGON, self.EIGHT, self.CLOVER]
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def get_mission_circuit(self):

        if not hasattr(self.parent.config, 'circuit') or self.parent.config.circuit is None:
            return None

        if self.parent.config.circuit in self.ALL_MISSIONS:
            return self.parent.config.circuit
        else:
            df = pd.DataFrame([])
            if os.path.isfile(self.parent.config.patch_path(self.parent.config.circuit)):
                df = pd.read_csv(self.parent.config.patch_path(self.parent.config.circuit), header=None)

            return df
    # ----------------------------------------------------------------------------------------------------------------------
    def takeoff(self):
        self.takeoff_quad()
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def takeoff_quad(self):
        self.takeoff_time_start = time.time()
        pos = self.parent.Controller.get_position()[0]
        self.takeoff_Z_start = pos[2] if pos is not None else 0.0
        self.parent.Controller.set_mode("AUTO.TAKEOFF")     # try "GUIDED" for ArduPilot
        time.sleep(0.5)
        attempts = 3
        while attempts > 0 and (not self.parent.Controller.get_mavros_state().get("armed", False)):
            self.parent.Controller.arm()
            time.sleep(1.0)
            attempts -= 1

        # PX4 climbs by its own AUTO.TAKEOFF mode once armed (to its MIS_TAKEOFF_ALT). The takeoff command is not sent to it:
        # its altitude is above sea level, so the 2.5 m it carried was under the ground, PX4 answered 'Already higher than
        # takeoff altitude' and stayed down until the takeoff's 30 s ran out.
        if self.parent.Controller.name != 'ROS2':
            self.parent.Controller.takeoff()

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def land(self):
        self.landing_time_start = time.time()
        self.parent.Controller.land()
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def is_takeoff_complete_quad(self):
        takeoff_min_duration = 10
        takeoff_max_duration = 30

        Zs = [p[2] for p in self.parent.positions[-20:]]
        Z_local_variance = numpy.std(Zs)
        pos = self.parent.Controller.get_position()[0]
        if pos is None:
            return False
        delta_Z = self.takeoff_Z_start - pos[2]

        if self.parent.Controller.name == 'Native' and abs(delta_Z)>=5.0:
            return True

        if (time.time() - self.takeoff_time_start >= takeoff_min_duration) and Z_local_variance<0.1 and abs(delta_Z)>2.0:return True
        if (time.time() - self.takeoff_time_start >= takeoff_max_duration):return True

        return False
    # ----------------------------------------------------------------------------------------------------------------------
    def is_takeoff_complete(self):
        return self.is_takeoff_complete_quad()
    # ----------------------------------------------------------------------------------------------------------------------
    def is_landing_complete(self):
        landing_min_duration = 10
        landing_max_duration = 20

        Z_global_min = (numpy.array(self.parent.positions)[:,2]).min()
        Zs = [p[2] for p in self.parent.positions[-20:]]
        Z_local_min = numpy.min(Zs)
        Z_local_variance = numpy.std(Zs)

        if abs(Z_local_min-Z_global_min)<=self.parent.config.tol_reach_dist_meters and Z_local_variance<0.1 and (time.time() - self.landing_time_start >= landing_min_duration):
            return True

        if (time.time() - self.landing_time_start >= landing_max_duration):
            return True

        return False
    # ----------------------------------------------------------------------------------------------------------------------
    def set_mission_by_name(self, mission_name, R, n_laps, dynamic_orientation=False, orientation_bias_deg=90, Z=None):

        n_queue = 0
        position, orientation = self.parent.Controller.get_position()
        position[2] = Z if Z is not None else position[2]

        if   mission_name == self.BACK_FORTH:n_queue = self.parent.PathPlanner.set_mission_back_forth(R=R, dynamic_orientation=dynamic_orientation, n_repeat=n_laps)
        elif mission_name == self.UP_DOWN:n_queue = self.parent.PathPlanner.set_mission_up_down(n_repeat=n_laps)
        elif mission_name == self.TRIANGLE:n_queue = self.parent.PathPlanner.set_mission_triangle(R=R, n_laps=n_laps)
        elif mission_name == self.SQUARE:n_queue = self.parent.PathPlanner.set_mission_circle(position=position, orientation=orientation, R=R, N=4, Z=Z, dynamic_orientation=dynamic_orientation, z_variance=0.0, n_repeat=n_laps, orientation_bias_deg=orientation_bias_deg)
        elif mission_name == self.RECT:n_queue = self.parent.PathPlanner.set_mission_circle(position=position, orientation=orientation, R=R, N=4, Z=Z, dynamic_orientation=dynamic_orientation, z_variance=0.0, n_repeat=n_laps, orientation_bias_deg=orientation_bias_deg)
        elif mission_name == self.STAR:n_queue = self.parent.PathPlanner.set_mission_circle(position=position, orientation=orientation, R=R, N=5, Z=Z, dynamic_orientation=dynamic_orientation, z_variance=0.0, n_repeat=n_laps, orientation_bias_deg=orientation_bias_deg)
        elif mission_name == self.HEXAGON:n_queue = self.parent.PathPlanner.set_mission_circle(position=position, orientation=orientation, R=R, N=6, Z=Z, dynamic_orientation=dynamic_orientation, z_variance=0.0, n_repeat=n_laps, orientation_bias_deg=orientation_bias_deg)
        elif mission_name == self.EIGHT:n_queue = self.parent.PathPlanner.set_mission_eight(R=R, N=8, Z=Z, dynamic_orientation=dynamic_orientation, z_variance=0.0, n_repeat=n_laps, orientation_bias_deg=orientation_bias_deg)
        elif mission_name == self.CLOVER:n_queue = self.parent.PathPlanner.set_mission_clover(R=R, N=6, Z=Z, dynamic_orientation=dynamic_orientation, z_variance=0.0, n_repeat=n_laps, orientation_bias_deg=orientation_bias_deg,rotate_deg=0)
        return n_queue
    # ----------------------------------------------------------------------------------------------------------------------
    def _popup(self, msg):
        self.parent.popup_message = msg
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def ensure_mission_ready(self):

        self._popup(f'Takeoff')

        self.takeoff()
        while not self.is_takeoff_complete():
            self.parent.HB.do_heartbeat()
            time.sleep(0.1)
            self.grab_and_process()

        if self.is_takeoff_complete():
            self._popup(f'Takeoff completed {self.parent.HB.get_frame_id()}')
            self.parent.Controller.takeoff_complete()
        else:
            self._popup(f'Takeoff failed {self.parent.HB.get_frame_id()}')

        self.grab_and_process(time_idle=3.0)

        dct_state = self.parent.Controller.get_mavros_state()
        ready_for_mission = dct_state['armed'] and dct_state['connected'] and dct_state['system_status'] >= 4
        if not ready_for_mission:
            self._popup(f'Not ready: {dct_state}')
            return False
        return ready_for_mission
    # ----------------------------------------------------------------------------------------------------------------------
    def ensure_circuit_set(self, mission_circuit):
        if mission_circuit is None:
            return

        self.n_queue = 0
        if   type(mission_circuit) == str:             self.n_queue = self.set_mission_by_name(mission_name=mission_circuit, R=self.parent.config.distance_xy_target, Z=self.parent.config.elevation_above_target, n_laps=1, dynamic_orientation=self.parent.config.dynamic_orientation, orientation_bias_deg=self.parent.config.orientation_bias_deg)
        elif isinstance(mission_circuit, pd.DataFrame):self.n_queue = self.parent.PathPlanner.set_mission_custom(mission_circuit.values[:, :3], 1, self.parent.position, self.parent.orientation_q, dynamic_orientation=True, orientation_bias_deg=0.0, nord_orientation=False)

        timeout = 1000
        stable_count = 0
        queue_positions_prev = int(self.parent.Controller.get_mission_state()['queue_positions'])

        while timeout > 0:
            self.parent.HB.do_heartbeat()
            self.grab_and_process()
            queue_positions = int(self.parent.Controller.get_mission_state()['queue_positions'])

            if queue_positions == 0:
                timeout -= 1
                if timeout <= 0:
                    self._popup('Failed to start mission')
                    return False
                time.sleep(0.01)
                continue

            if queue_positions <= queue_positions_prev:
                stable_count += 1
                if stable_count >= 1:
                    return True
            else:
                stable_count = 0
                queue_positions_prev = queue_positions

            timeout -= 1
            if timeout <= 0:
                self._popup('Mission setup timeout')
                return False

            time.sleep(0.01)
        return False
    # ----------------------------------------------------------------------------------------------------------------------
    def stop_all(self):
        dtc_state = self.parent.Controller.get_mission_state()
        while 'queue_positions' not in dtc_state:
            time.sleep(0.1)
            dtc_state = self.parent.Controller.get_mission_state()

        need_pause = self.parent.Controller.get_mission_state()['queue_positions'] > 0
        while self.parent.Controller.get_mission_state()['queue_positions'] != 0:
            self.parent.Controller.set_empty_queue()
            time.sleep(0.1)

        self.parent.Controller.set_velocity((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))

        if need_pause:
            time.sleep(1)

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def fly_to_default_z(self):
        self.stop_all()
        pos = numpy.array(self.parent.position, dtype=float)
        pos[2] = self.parent.config.SITL_target_Z
        self.parent.MissionPlanner3D.activate(self.parent.MissionPlanner3D.mode_hang_at_position, mission_min_duration=3.0, mission_max_duration=20.0, mission_target_static=pos)
        while not self.parent.MissionPlanner3D.is_complete() and not self.parent.interrupt:
            time.sleep(0.01)
            self.parent.HB.do_heartbeat()
            self.grab_and_process()
            self.parent.MissionPlanner3D.callback_mission()
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def fly_to_point(self, point, max_duration=30.0, stop=None):
        # to a point (the experiment's own metres), then hold there: the operator console's go_to and move, and a
        # plan's steps. stop() is the console's rule of the flight: when it says True the flight ends where it is.
        self.parent.MissionPlanner3D.activate(self.parent.MissionPlanner3D.mode_hang_at_position, mission_min_duration=3.0, mission_max_duration=max_duration, mission_target_static=numpy.array(point, dtype=float))
        while not self.parent.MissionPlanner3D.is_complete() and not self.parent.interrupt and not (stop is not None and stop()):
            time.sleep(0.01)
            self.parent.HB.do_heartbeat()
            self.grab_and_process()
            self.parent.process_key(None)
            self.parent.MissionPlanner3D.callback_mission()
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def fly_home(self):
        self._popup(f'Back Home {self.parent.HB.get_frame_id()}')
        mission_target_static = numpy.array([0, 0, self.parent.position[2]])
        self.parent.MissionPlanner3D.activate(self.parent.MissionPlanner3D.mode_hang_at_position, mission_min_duration=3.0, mission_max_duration=30,mission_target_static=mission_target_static)
        self.parent.popup_message = self.parent.MissionPlanner3D.mode
        while not self.parent.MissionPlanner3D.is_complete() and not self.parent.interrupt:
            time.sleep(0.01)
            self.parent.HB.do_heartbeat()
            self.grab_and_process()
            self.parent.MissionPlanner3D.callback_mission()

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def fly_land_quad(self):
        self.stop_all()
        self._popup(f'Landing {self.parent.HB.get_frame_id()}')
        self.land()

        while not self.is_landing_complete():
            time.sleep(0.01)
            self.parent.HB.do_heartbeat()
            self.grab_and_process()

        self._popup(f'Landing completed {self.parent.HB.get_frame_id()}')
        if not self.parent.console_mode:      # the console's session goes on after a landing: it may take off again
            self.parent.should_be_closed = True
        return
    # ----------------------------------------------------------------------------------------------------------------------
    # ----------------------------------------------------------------------------------------------------------------------
    def fly_land(self):
        return self.fly_land_quad()
    # ----------------------------------------------------------------------------------------------------------------------
    def cycle_fly_circuit(self):

        queue_positions = numpy.inf
        last_heartbeat = time.time()
        while (not self.parent.should_be_closed) and (not self.parent.interrupt) and queue_positions > 0 and (time.time() - last_heartbeat < 4000):
            time.sleep(0.01)
            self.parent.HB.do_heartbeat()
            self.parent.TP.tic('communication')
            queue_positions = self.parent.Controller.get_mission_state()['queue_positions']
            last_heartbeat = time.time()
            self.grab_and_process()
            self.parent.process_key(self.parent.UI.get_key())

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def cycle_fly_follow(self):
        cnt_miss = 0
        cnt_hit = 0
        self.parent.MissionPlanner2D.activate(self.parent.MissionPlanner2D.mode_rotate_at_position, mission_min_duration=15, mission_max_duration=self.parent.config.mission_max_duration)

        while (not self.parent.MissionPlanner2D.mission_failed) and (not self.parent.MissionPlanner2D.party) and (not self.parent.should_be_closed) and (not self.parent.interrupt):
            time.sleep(0.01)
            self.parent.HB.do_heartbeat()
            self.grab_and_process()
            self.parent.process_key(self.parent.UI.get_key())

            if self.parent.ROI is not None:
                cnt_miss = 0
                cnt_hit += 1
                if self.parent.MissionPlanner2D.mode == self.parent.MissionPlanner2D.mode_rotate_at_position:
                    if self.target_steady():
                        self.parent.MissionPlanner2D.mode = self.parent.MissionPlanner2D.mode_follow_target_air
                else:
                    self.parent.MissionPlanner2D.mode = self.parent.MissionPlanner2D.mode_follow_target_air
            else:
                cnt_hit = 0
                cnt_miss += 1
                if cnt_miss == 15:
                    self.stop_all()
                    self.parent.MissionPlanner2D.PID.reset()
                if cnt_miss > 15:
                    self.parent.MissionPlanner2D.mode = self.parent.MissionPlanner2D.mode_rotate_at_position
                # Differentiate timeout: allow a longer search during initial target acquisition
                max_miss_frames = 1000 if not self.parent.MissionPlanner2D.target_seen_this_lap else 300
                if cnt_miss >= max_miss_frames:
                    self.parent.MissionPlanner2D.mission_failed = True
                    break

            self.parent.MissionPlanner2D.callback_mission(self.parent.ROI, self.parent.target_current)

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def draw_after_lap(self,image,is_held):
        # the lap's last frame, kept on the screen: a green border when the target was held at the follow distance,
        # greyed lines when the lap failed (the target lost, or the drone nearer than the minimum)

        if image is None:
            return image

        if self.last_image is None:
            self.last_image = image.copy()

        if is_held:
            image = tools_draw_numpy.draw_rect(self.last_image.copy(), 2, 2, self.parent.W - 2, self.parent.H - 2,(0, 160, 0), w=6, alpha_transp=1)
        else:
            image = self.last_image.copy()
            image[numpy.arange(0, image.shape[0],2),:self.parent.W] = 127

        return image
    # ----------------------------------------------------------------------------------------------------------------------
    def target_seen_rate(self):
        N = self.parent.config.n_frames_target_ready
        if len(self.parent.ROIs)<N/10:
            return 0.0

        I = numpy.array([(0 if ROI is None else 1.0) for ROI in self.parent.ROIs])
        rate = sum(I[-N:])/N
        return rate
    # ----------------------------------------------------------------------------------------------------------------------
    def target_steady(self):
        # the target has been in the frame for the last frames: the search ends and the following begins
        if self.target_seen_rate()>=0.95:
            return True

        return False
    # ----------------------------------------------------------------------------------------------------------------------
    def run_mission_follow_me(self,n_teleport_cycles=0):

        self.ensure_mission_ready()
        self.parent.MissionPlanner2D.PID.reset_log()
        self.fly_laps(n_teleport_cycles)

        if not self.parent.should_be_closed:
            self.stop_all()
            self.parent.MissionPlanner2D.mode = None
            self.parent.Controller.update_config(self.parent.config)
            self.fly_land()

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def fly_laps(self, n_teleport_cycles=0, final_lap=True):
        # the following itself, in the air: n laps with the target put ahead of the drone, then (final_lap) one more
        # where the target is. In a lap the drone finds the target, comes to the follow distance and keeps it there
        # (utils_planner_mission_2d.update_hold). The operator console flies it too (utils_console.py), and may
        # interrupt it.
        self.parent.do_follow_me = True

        n = n_teleport_cycles
        while (n >= (0 if final_lap else 1)) and (not self.parent.should_be_closed) and (not self.parent.interrupt):
            if n>0:
                self.fly_to_default_z()
                if self.parent.interrupt:
                    break
                d = numpy.linalg.norm([self.parent.config.SITL_target_X, self.parent.config.SITL_target_Y])
                # Align target path initial orientation directly away from the drone
                rotate_deg = int(self.parent.yaws[-1] * 180.0 / numpy.pi - 90.0) % 360
                self.parent.reset_target((self.parent.position[0] + d * numpy.cos(self.parent.yaws[-1]),self.parent.position[1] + d * numpy.sin(self.parent.yaws[-1]),self.parent.config.SITL_target_Z),rotate_deg=rotate_deg)
                lap_id = 1 + n_teleport_cycles - n
                self.parent.MissionPlanner2D.PID.reset(lap_id=lap_id)
                self.parent.Controller.set_lap_id(lap_id)
                self.parent.MissionPlanner2D.start_lap()
                self.parent.ROIs = []
                self.last_image = None
                self.stop_all()
                self._popup(f'Lap {lap_id} / {n_teleport_cycles}')
            else:
                self._popup('Final lap')

            self.cycle_fly_follow()
            self.parent.Console.lap_end()         # the operator console measures each lap (read_laps)
            n-=1

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def fly_find(self, max_duration=40.0):
        # the search of a lap without the following after it (the operator console's find_target): the drone turns in
        # place, climbing to the search height, until the target has been in the frame for the last frames; then it
        # stops, facing it. True: the target is in the frame.
        planner = self.parent.MissionPlanner2D
        self.stop_all()
        self.parent.ROIs = []
        planner.activate(planner.mode_rotate_at_position, mission_max_duration=max_duration)
        found = False
        while (not found) and (not planner.is_complete()) and (not self.parent.should_be_closed) and (not self.parent.interrupt):
            time.sleep(0.01)
            self.parent.HB.do_heartbeat()
            self.grab_and_process()
            self.parent.process_key(self.parent.UI.get_key())
            found = self.parent.ROI is not None and self.target_steady()
            if not found:
                planner.callback_mission(self.parent.ROI, self.parent.target_current)
        self.parent.Controller.set_velocity((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        return found
    # ----------------------------------------------------------------------------------------------------------------------
    def run_mission_console(self):
        # no fixed mission: the drone waits for the operator console's commands (buttons, a typed or spoken line)
        self.parent.Console.run()
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def run_mission_manual(self):

        self.ensure_mission_ready()
        self.cycle_fly_manual()
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def run_mission_circuit_quad(self):

        self.ensure_mission_ready()
        self.ensure_circuit_set(self.get_mission_circuit())
        self.cycle_fly_circuit()
        self.fly_home()
        self.fly_land()
        self._popup(f'Landing completed {self.parent.HB.get_frame_id()}')

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def _generate_named_circuit_positions(self, mission_name, R, Z):
        pos, _ = self.parent.Controller.get_position()
        cx, cy = (float(pos[0]), float(pos[1])) if pos is not None else (0.0, 0.0)
        N = {'triangle': 3, 'square': 4, 'rect': 4, 'star': 5, 'hexagon': 6, 'eight': 8, 'clover': 6}.get(mission_name, 8)
        angles = numpy.linspace(0, 2 * numpy.pi, N + 1)[:-1]
        return numpy.array([[cx + R * numpy.cos(a), cy + R * numpy.sin(a), Z] for a in angles])
    # ----------------------------------------------------------------------------------------------------------------------
    def _build_circuit_positions(self):
        """Returns (positions_local_xyz, waypoints_gps) or (None, None)."""
        mission_circuit = self.get_mission_circuit()
        if mission_circuit is None:
            return None, None
        converter = self.parent.Convert_GPS
        R = float(getattr(self.parent.config, 'distance_xy_target',  200.0))
        Z = float(getattr(self.parent.config, 'elevation_above_target', 50.0))
        if isinstance(mission_circuit, pd.DataFrame):
            positions = mission_circuit.values[:, :3].astype(float)
        else:
            positions = self._generate_named_circuit_positions(mission_circuit, R=R, Z=Z)
        positions[:, 2] = Z
        waypoints_gps = [converter.relative_to_gps(p[0], p[1], p[2]) for p in positions]
        return positions, waypoints_gps
    # ----------------------------------------------------------------------------------------------------------------------

    # ----------------------------------------------------------------------------------------------------------------------
    def prepare_debug_info(self,brief_info=False):

        frame_id = self.parent.HB.get_frame_id()
        delta_time = self.parent.HB.get_delta_time()
        fps = self.parent.HB.get_fps()

        msg_header = '%06d | %.1f sec | %.1f fps' % (frame_id, delta_time, fps)
        msg_header+= ' @ %dp'%self.parent.H if self.parent.H is not None else ''

        msg_ego1, msg_ego2, msg_target, msg_mission, msg_diag = '', '', '' ,'' ,''

        if not brief_info:
            eye_drone, q = self.parent.Controller.get_position()
            if eye_drone is None or q is None:
                return msg_header, msg_ego1, msg_ego2, msg_target, msg_mission, msg_diag
            velocity_linear, velocity_angular = self.parent.Controller.get_velocity()
            if velocity_linear is None: velocity_linear = numpy.zeros(3)
            roll_drone, pitch_drone, yaw_drone = self.parent.PathPlanner.to_euler(q)
            msg_ego1 = 'ypr=(%.1f, %.1f, %.1f) fov = %d cam pitch = %d' % (yaw_drone * 180 / numpy.pi,pitch_drone * 180 / numpy.pi,roll_drone * 180 / numpy.pi, self.parent.config.fov_deg,self.parent.config.cam_pitch_deg)
            msg_ego2 = 'eye=(%.1f, %.1f, %.1f) | V = %.1f m/s | Vmax = %.1f m/s' % (eye_drone[0], eye_drone[1], eye_drone[2],numpy.linalg.norm(velocity_linear),self.parent.config.v_max)

            if self.parent.target_current is not None:
                msg_target = 'trg=(%.1f, %.1f, %.1f)' % (self.parent.target_current[0], self.parent.target_current[1], self.parent.target_current[2])
                msg_target+= ' | V = %.1f m/s'%self.parent.Controller_Target.PID.config.v_max if (self.parent.Grabber_SITL.name == 'Grabber GL' and self.parent.config.circuit_target is not None) else ''
                msg_target+= ' | %.1fm'%numpy.linalg.norm(numpy.array(self.parent.target_current)-numpy.array(eye_drone))
                if self.parent.ROI is not None:
                    roi = self.parent.ROI
                    target_diag_px = ((roi[2]-roi[0])**2 + (roi[3]-roi[1])**2) ** 0.5
                    hold_rate = int(100*self.parent.MissionPlanner2D.hold_rate)
                    msg_target += f' | {target_diag_px:.1f}px'
                    msg_target += ' | held %d%%'%hold_rate if hold_rate >0 else ''

            if self.parent.MissionPlanner2D.mode is not None and self.parent.MissionPlanner2D.mission_time_start is not None and self.parent.MissionPlanner2D.mission_max_duration is not None:
                msg1 =  f' {time.time()-self.parent.MissionPlanner2D.mission_time_start:.0f}' if self.parent.MissionPlanner2D.mission_time_start is not None else ''
                msg2 =  f'/{self.parent.MissionPlanner2D.mission_max_duration:.0f}'
                msg_mission=f'{self.parent.MissionPlanner2D.mode}' + msg1 + msg2

            if self.parent.MissionPlanner2D.party   :msg_mission = '[*] Held at the follow distance'
            if self.parent.MissionPlanner2D.too_close:msg_mission = '[!] Too close'
            msg_diag = self.parent.MissionPlanner2D.get_diag_msg()

        return msg_header, msg_ego1, msg_ego2, msg_target, msg_mission, msg_diag
    # ----------------------------------------------------------------------------------------------------------------------
    def print_debug_info(self,image=None,brief_info=False,font_size=14):

        if not self.parent.do_debug_info:
            return image

        msg_header, msg_ego1, msg_ego2, msg_target, msg_mission,msg_diag = self.prepare_debug_info(brief_info=brief_info)

        if image is None:
            return image

        light_bg = image[:127, :200].mean() > 127
        clr_bg = (255, 255, 255) if light_bg else (32, 32, 32)
        color_fg = (32, 32, 32) if light_bg else (255, 255, 255)
        color_amber = tools_draw_numpy.color_dark_amber if light_bg else tools_draw_numpy.color_amber
        space = font_size + 2

        image = tools_draw_numpy.draw_text_super_fast(image, msg_header , (0, space * 1), color_fg=color_fg, clr_bg=clr_bg,font_size=font_size)
        image = tools_draw_numpy.draw_text_super_fast(image, msg_ego1   , (0, space * 2), color_fg=color_fg, clr_bg=clr_bg,font_size=font_size)
        image = tools_draw_numpy.draw_text_super_fast(image, msg_ego2   , (0, space * 3), color_fg=color_fg, clr_bg=clr_bg,font_size=font_size)
        image = tools_draw_numpy.draw_text_super_fast(image, msg_target , (0, space * 4), color_fg=color_amber,clr_bg=clr_bg, font_size=font_size)
        image = tools_draw_numpy.draw_text_super_fast(image, msg_mission, (0, space * 5), color_fg=color_fg,clr_bg=clr_bg, font_size=font_size)
        image = tools_draw_numpy.draw_text_super_fast(image, msg_diag   , (0, space * 6), color_fg=color_fg,clr_bg=clr_bg, font_size=font_size)

        if self.parent.popup_message is not None:
            image = tools_draw_numpy.draw_text_super_fast(image, self.parent.popup_message, (0, space * 7), color_fg=color_fg,clr_bg=clr_bg, font_size=font_size)
            self.parent.popup_message_lifetime += 1
            if self.parent.popup_message_lifetime > 30:
                self.parent.popup_message = None
        else:
            self.parent.popup_message_lifetime = 0
        return image
    # ----------------------------------------------------------------------------------------------------------------------
    def grab_and_process(self,time_idle=None):
        return self.grab_and_process_cv(time_idle)

    # ----------------------------------------------------------------------------------------------------------------------
    def draw_detects(self, image, rects, labels=None, colors=(0, 128, 255),w=1):
        if labels is None:
            labels = ['' for r in rects]

        colors = [colors] * len(rects) if isinstance(colors, tuple) else colors

        for rect, label,color in zip(rects, labels,colors):
            col_left, row_up, col_right, row_down = rect
            image = tools_draw_numpy.draw_line_fast(image, int(row_up),   int(col_left), int(row_up), int(col_right),color, w=w)
            image = tools_draw_numpy.draw_line_fast(image, int(row_down), int(col_left), int(row_down), int(col_right),color, w=w)
            image = tools_draw_numpy.draw_line_fast(image, int(row_up),   int(col_left), int(row_down), int(col_left),color, w=w)
            image = tools_draw_numpy.draw_line_fast(image, int(row_up),   int(col_right), int(row_down), int(col_right),color, w=w)

            if label != '':
                color_fg = (0, 0, 0) if 10 * color[0] + 60 * color[1] + 30 * color[2] > 100 * 128 else (255, 255, 255)
                image = tools_draw_numpy.draw_text_fast(image, str(label), (int(col_left), int(row_up)), color_fg=color_fg,clr_bg=color, font_size=16)

        return image
    # ----------------------------------------------------------------------------------------------------------------------
    def grab_and_process_cv(self, time_idle=None):

        self.parent.TP.tic('grab')
        self.parent.position, self.parent.orientation_q = self.parent.Controller.get_position()
        if self.parent.position is None or self.parent.orientation_q is None:
            return None
        self.parent.positions.append(self.parent.position)
        self.parent.target_current = self.parent.Grabber_SITL.get_target_position()
        if self.parent.target_current is not None:
            self.parent.targets.append(self.parent.target_current)
        self.parent.yaws.append(Rotation.from_quat(self.parent.orientation_q).as_euler('xyz')[2])

        image = self.parent.grab_frame()

        if image is not None:
            self.parent.H, self.parent.W = image.shape[:2]

        self.parent.TP.tic('perception')
        df_det_frame = self.parent.process_frame_gt()

        self.parent.TP.tic('track ROI with SOT')
        self.parent.ROI = None if df_det_frame is None or df_det_frame.empty else df_det_frame.sort_values(by=['lifetime'], ascending=False)[['x1', 'y1', 'x2', 'y2']].values[0]
        self.parent.ROIs.append(self.parent.ROI)

        self.parent.TP.tic('logging: print_debug_info')
        image = self.print_debug_info(image)

        self.parent.TP.tic('logging: draw_detects')
        if image is not None and self.parent.ROI is not None:
            image = self.draw_detects(image, [self.parent.ROI], colors=tools_draw_numpy.color_amber, w=3)

        self.parent.TP.tic('IO: save df_track2')
        trg = self.parent.target_current
        if df_det_frame is None or df_det_frame.empty:
            df_det_frame = pd.DataFrame([{'frame_id': int(self.parent.HB.get_frame_id()), 'track_id': None, 'lifetime': None, 'time': datetime.datetime.fromtimestamp(time.time()).strftime('%H:%M:%S.%f')[:-4], 'x1': None, 'y1': None, 'x2': None, 'y2': None, 'conf': None, 'class_ids': None, 'class_name': None, 'x': self.parent.position[0], 'y': self.parent.position[1], 'z': self.parent.position[2], 'x_trg': trg[0] if trg is not None else None, 'y_trg': trg[1] if trg is not None else None, 'z_trg': trg[2] if trg is not None else None, 'roll': None, 'pitch': None, 'yaw': None}])
        else:
            df_det_frame[['x','y','z']] = self.parent.position
            df_det_frame[['x_trg','y_trg','z_trg']] = trg if trg is not None else None
            df_det_frame[['roll','pitch','yaw']] = self.parent.PathPlanner.to_euler(self.parent.orientation_q)
        self.parent._df_buffer.append(df_det_frame)

        self.parent.TP.tic('logging: BEV image')
        if (self.parent.config.BEV_mode is not None) and self.parent.Grabber_SITL is not None:

            yaw = -self.parent.yaws[-1]
            if self.parent.Grabber_SITL.name == 'Grabber Airsim':
                yaw+=numpy.pi

            if self.parent.config.BEV_mode == 'static':
                image_BEV = self.parent.Grabber_SITL.construct_BEV2(self.parent.positions, yaw, self.parent.PathPlanner.mission_3d_pos_gps, self.parent.targets)
            else:
                image_BEV = self.parent.Grabber_SITL.construct_BEV2_dynamic(self.parent.positions, yaw, self.parent.PathPlanner.mission_3d_pos_gps, self.parent.targets)

            if image is not None:
                image_BEV = cv2.resize(image_BEV, (image_BEV.shape[1] * image.shape[0] // image_BEV.shape[0], image.shape[0]))
                image = numpy.concatenate((image, image_BEV), axis=1)
            else:
                image_BEV = cv2.resize(image_BEV, (image_BEV.shape[1] * self.parent.config.SITL_H // image_BEV.shape[0], self.parent.config.SITL_H))
                image = image_BEV

            image = self.parent.Grabber_SITL.construct_Z_yaw_image(image, self.parent.positions, self.parent.yaws, mission_3d_pos=self.parent.PathPlanner.mission_3d_pos_gps, mission_3d_yaw=self.parent.PathPlanner.mission_3d_yaw, targets=self.parent.targets)

        if self.parent.MissionPlanner2D.party or self.parent.MissionPlanner2D.mission_failed:
            image = self.draw_after_lap(image,is_held=self.parent.MissionPlanner2D.party)

        if image is not None:
            self.parent.UI.set_image(image)
            if self.parent.Saver is not None:
                self.parent.Saver.append_frame(image)
        self.parent.TP.tic('UI')

        if time_idle is not None:
            start_time = time.time()
            while time.time() - start_time < time_idle:
                time.sleep(0.01)
                if self.parent.UI is not None:
                    self.grab_and_process()

        return
    # ----------------------------------------------------------------------------------------------------------------------
