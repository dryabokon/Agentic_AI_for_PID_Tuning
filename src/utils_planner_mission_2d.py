import numpy
import pandas as pd
import time
from scipy.spatial.transform import Rotation
# ----------------------------------------------------------------------------------------------------------------------
import utils_PID_reporting
import utils_PID_tuner_deterministic
import utils_PID_05_follow
#----------------------------------------------------------------------------------------------------------------------
class MissionPlanner:
    def __init__(self,Controller,config,pid_params):
        self.mode = None
        self.config = config
        self.Controller = Controller

        self.pid_params = pid_params

        self.PID = utils_PID_05_follow.PID_Follow(config, pid_params)

        self.Reporter = utils_PID_reporting.PID_Report(config, pid_params)
        self.Tuner = utils_PID_tuner_deterministic.PID_Tuner(pid_params)

        self.df_log_reach = pd.DataFrame([])
        self.define_modes()

        self.H = config.SITL_H
        self.W = config.SITL_W
        self.mission_time_start = None
        self.mission_max_duration = None
        self.mission_min_duration = None
        self.mission_ROI_static = None
        self.mission_target_reached = False
        self.party = False                # the lap is done: the target was held at the follow distance
        self.mission_failed = False       # the lap failed: the target was lost, or the drone came too near (too_close)
        self.too_close = False
        self.hold_since = None            # since when the target has been inside the follow band without a break
        self.hold_rate = 0.0              # 0..1 of config.follow_hold_s

        self.search_left_right = -1
        self.ver_dir_at_escape = 0
        self.diag_at_escape = 0.0
        self.target_seen_this_lap = False
        self.yaw_at_escape = 0.0
        self.msg_diag = ''

        self.cnt_miss = 0
        self.cnt_hit = 0

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def from_euler(self, roll, pitch, yaw):return Rotation.from_euler('xyz', [roll, pitch, yaw]).as_quat()
    def to_euler(self, q):return Rotation.from_quat(q).as_euler('xyz')
    # ----------------------------------------------------------------------------------------------------------------------
    def update_config(self,config):
        self.config = config
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def get_diag_msg(self):
        res = self.msg_diag
        return res
    # ----------------------------------------------------------------------------------------------------------------------
    def define_modes(self):
        self.mode_follow_target_air = 'follow_target_air'
        self.mode_rotate_at_position = 'mode_rotate_at_position'
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def activate(self,mode,mission_min_duration=None,mission_max_duration=None,mission_target_static=None):

        self.mission_time_start = time.time()
        self.mission_target_reached = False
        self.mission_min_duration = mission_min_duration
        self.mission_max_duration = mission_max_duration
        self.mission_ROI_static = mission_target_static
        self.mode = mode
        self.cnt_miss = 0
        self.cnt_hit = 0
        self.target_seen_this_lap = False
        self.diag_at_escape = 0.0
        self.yaw_at_escape = 0.0
        self.search_yaw_offset = 0.0
        self._search_time_prev = None
        self.hold_since = None
        self.hold_rate = 0.0

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def deactivate(self):
        self.mode = None
        self.mission_target_reached = False
        self.mission_time_start = None
        self.mission_max_duration = None
        self.mission_min_duration = None
        self.mission_ROI_static = None

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def start_lap(self):
        self.party = False
        self.mission_failed = False
        self.too_close = False
        self.hold_since = None
        self.hold_rate = 0.0
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def update_hold(self, distance_m, now=None):
        # The lap's two rules, on the distance to the target (the simulator's own where it is known, else read off
        # the target's size in the frame): nearer than the minimum fails the lap; the lap counts when the target has
        # been kept between the minimum and the maximum for follow_hold_s without a break.
        now = time.time() if now is None else now
        d_min, d_max = self.PID.follow_min_distance_m, self.PID.follow_max_distance_m
        if distance_m < d_min:
            self.too_close = True
            self.mission_failed = True
            self.hold_since = None
            self.hold_rate = 0.0
            self.msg_diag = 'too close: %.1f m < %.1f m' % (distance_m, d_min)
            return self.hold_rate
        if distance_m <= d_max:
            if self.hold_since is None:
                self.hold_since = now
            hold_s = float(getattr(self.config, 'follow_hold_s', 30.0))
            self.hold_rate = 1.0 if hold_s <= 0 else min(1.0, (now - self.hold_since) / hold_s)
        else:
            self.hold_since = None
            self.hold_rate = 0.0
        if self.config.do_party and self.hold_rate >= 1.0:
            self.party = True
        return self.hold_rate
    # ----------------------------------------------------------------------------------------------------------------------
    def mission_follow_target_air(self, ROI, target_current=None):

        if ROI is None:
            self.cnt_hit = 0
            self.cnt_miss += 1
            if self.cnt_miss > 15:            # out of the frame for longer than a blink: the hold starts again
                self.hold_since = None
                self.hold_rate = 0.0
            if self.cnt_miss == 1:
                self.ver_dir_at_escape = numpy.sign(self.pid_params.error_ver_filtered)
                self.diag_at_escape = getattr(self.pid_params, 'diag_filtered', 0.0)
                eye_drone, q = self.Controller.get_position()
                _, _, yaw = self.to_euler(q)
                self.yaw_at_escape = yaw
            self.PID.log_escape_frame()
            self.Tuner.req_id += 1
            if getattr(self.config, 'tuner_on', False) and self.Tuner.req_id % self.config.tuner_period == 0:
                df_log = pd.DataFrame(self.PID._log_buffer) if self.PID._log_buffer else pd.DataFrame([])
                self.df_log_reach = self.Reporter.enrich_logs(df_log)
                changes, _ = self.Tuner.do_tune(self.df_log_reach)
                self.msg_diag = 'escape ' + ('%s' % (' '.join(['%s:%+.2f(%+.2f)' % (n, nv, nv-ov) for n, ov, nv in changes if abs(nv-ov) > 0.01]) if changes else 'no changes'))
            return

        self.target_seen_this_lap = True
        self.cnt_miss=0
        self.cnt_hit+=1

        eye_drone, q = self.Controller.get_position()
        roll, pitch, yaw = self.to_euler(q)

        distance_m = float(numpy.linalg.norm(numpy.array(target_current) - numpy.array(eye_drone))) if target_current is not None else self.PID.distance_by_size(ROI)
        self.update_hold(distance_m)

        dist_xy = numpy.linalg.norm(numpy.array(target_current[:2]) - numpy.array(eye_drone[:2])) if target_current is not None else self.config.distance_xy_target
        cmd_hor, cmd_ver,cmd_fwd = self.PID.evaluate_cmds(ROI, pitch_rad=pitch, dist_xy=dist_xy)
        if self.PID._row_pending is not None:
            self.PID._row_pending['target_distance_m'] = distance_m if target_current is not None else numpy.nan
            self.PID._row_pending['follow_hold_rate'] = self.hold_rate
            self.PID._row_pending['too_close'] = int(self.too_close)

        velocity_lin,velocity_yaw_rad_per_sec = self.PID.evaluate_velocity_from_commands(yaw, self.config.cam_pitch_deg + pitch * 180.0 / numpy.pi, self.config.v_max, self.config.v_rpm_max, cmd_hor, cmd_ver, cmd_fwd)
        self.Controller.set_velocity(velocity_lin, [0.0, 0.0, velocity_yaw_rad_per_sec])
        self.search_left_right = +1 if cmd_hor >= 0 else -1

        self.Tuner.req_id += 1

        df_log = pd.DataFrame(self.PID._log_buffer) if self.PID._log_buffer else pd.DataFrame([])
        self.df_log_reach = self.Reporter.enrich_logs(df_log)
        if getattr(self.config, 'tuner_on', False) and self.Tuner.req_id % self.config.tuner_period == 0:

            res_changes = []
            changes, states = self.Tuner.do_tune(self.df_log_reach)

            for param_name, value_old, value_new in changes:
                delta = value_new - value_old
                if abs(delta) > 0.01:
                    res_changes.append('%s:%+.2f(%+.2f)' % (param_name, value_new, delta))

            self.msg_diag = '%s' % (' '.join(res_changes) if res_changes else 'no changes')

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def mission_rotate_at_position(self,ROI):
        eye_drone, q = self.Controller.get_position()
        roll, pitch, yaw = self.to_euler(q)

        now = time.time()
        if self._search_time_prev is None:
            dt = 0.05
        else:
            dt = now - self._search_time_prev
        self._search_time_prev = now

        if not self.target_seen_this_lap:
            # Initial search: rotate in place, but pause if target is in view to allow lock-on.
            # Also, climb/descend towards the desired tracking altitude (18m) so we don't get stuck at teleport altitude.
            v_fwd = 0.0
            yaw_factor = 0.0 if ROI is not None else 0.6
            
            desired_z = self.config.SITL_target_Z + self.config.elevation_above_target
            current_z = eye_drone[2]
            z_err = desired_z - current_z
            if abs(z_err) > 1.0:
                v_z = numpy.sign(z_err) * self.config.v_max * 0.4
            else:
                v_z = 0.0
                
            fly_yaw = yaw
            yaw_rate = self.search_left_right * self.config.v_rpm_max * 2 * numpy.pi / 60 * yaw_factor
        elif self.ver_dir_at_escape != 0:
            # Linear Vertical Recovery (LVR): fly straight along escape yaw heading and climb/descend directly
            v_fwd = self.config.v_max * 0.5
            v_z = -self.ver_dir_at_escape * self.config.v_max * 0.4

            # Clamp altitude during search to avoid climbing/descending out of bounds
            current_z = eye_drone[2]
            if v_z > 0.0 and current_z >= 22.0:
                v_z = 0.0
            elif v_z < 0.0 and current_z <= 5.0:
                v_z = 0.0

            fly_yaw = self.yaw_at_escape
            yaw_rate = 0.0
        else:
            # Helical spiral search along escape heading for horizontal escapes
            diag = getattr(self, 'diag_at_escape', 0.0)
            if diag < 40.0:
                fwd_factor = 0.40
                yaw_factor = 0.4
            elif diag > 80.0:
                fwd_factor = 0.05
                yaw_factor = 0.8
            else:
                ratio = (diag - 40.0) / 40.0
                fwd_factor = 0.40 - 0.35 * ratio
                yaw_factor = 0.4 + 0.4 * ratio

            v_fwd = self.config.v_max * fwd_factor
            v_z = 0.0

            # Curve flight path heading in escape direction to stay on clover loops
            self.search_yaw_offset += self.search_left_right * dt * 0.15
            fly_yaw = self.yaw_at_escape + self.search_yaw_offset
            # Wrap yaw to [-pi, pi]
            fly_yaw = (fly_yaw + numpy.pi) % (2 * numpy.pi) - numpy.pi
            yaw_rate = self.search_left_right * self.config.v_rpm_max * 2 * numpy.pi / 60 * yaw_factor

        v_x = v_fwd * numpy.cos(fly_yaw)
        v_y = v_fwd * numpy.sin(fly_yaw)

        self.Controller.set_velocity([v_x, v_y, v_z], [0.0, 0.0, yaw_rate])

        # Log search telemetry
        self.PID.log_search_frame(v_x, v_y, v_z, yaw_rate)
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def is_complete(self):
        if self.mission_time_start is None:
            return True

        current_elapsed_time = time.time() - self.mission_time_start
        min_duration_met = (self.mission_min_duration is None or current_elapsed_time >= self.mission_min_duration)
        max_duration_exceeded = (self.mission_max_duration is not None and current_elapsed_time >= self.mission_max_duration)
        return max_duration_exceeded or (self.mission_target_reached and min_duration_met)
    # ----------------------------------------------------------------------------------------------------------------------
    def save_log(self):
        df_log = pd.DataFrame(self.PID._log_buffer) if self.PID._log_buffer else pd.DataFrame([])
        if not df_log.empty: df_log.to_csv(self.config.folder_out+'df_PID_ext.csv',index=False,float_format='%+.5f')
        if not self.df_log_reach.empty:self.df_log_reach.to_csv(self.config.folder_out + 'df_PID_metrics.csv', index=False, float_format='%+.5f')
        model_path = getattr(self.config, 'rl_tuner_model_path', None)
        if hasattr(self.Tuner, 'save') and model_path:
            self.Tuner.save(model_path)
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def callback_mission(self,ROI=None,target_current=None):

        if self.mode is None or self.mission_time_start is None:
            return

        if self.is_complete():
            self.mode = None
            return

        if self.mission_target_reached:
            return

        if self.mission_ROI_static is not None:
            ROI = self.mission_ROI_static.copy()

        if   self.mode is None: return
        elif self.mode == self.mode_follow_target_air     :self.mission_follow_target_air(ROI,target_current)
        elif self.mode == self.mode_rotate_at_position    :self.mission_rotate_at_position(ROI)

        return

    # ----------------------------------------------------------------------------------------------------------------------
    @property
    def party(self):
        return getattr(self.pid_params, 'party', False)

    @party.setter
    def party(self, value):
        self.pid_params.party = value
    # ----------------------------------------------------------------------------------------------------------------------
    # ----------------------------------------------------------------------------------------------------------------------