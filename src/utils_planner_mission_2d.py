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

        self.PID      = utils_PID_05_follow.PID_Follow(config, pid_params)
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
        self.party = False
        self.mission_failed = False

        self.search_left_right = -1
        self.ver_dir_at_escape = 0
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
        self.mode_catch_target_air = 'catch_target_air'
        self.mode_follow_target_air = 'follow_target_air'
        self.mode_rotate_at_position = 'mode_rotate_at_position'
        self.mode_preparty = 'preparty'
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
    def mission_follow_target_air(self, ROI, target_current=None):

        if ROI is None:
            self.cnt_hit = 0
            self.cnt_miss += 1
            if self.cnt_miss == 1:
                self.ver_dir_at_escape = numpy.sign(self.pid_params.error_ver_filtered)
            self.PID.log_escape_frame()
            self.Tuner.req_id += 1
            if self.Tuner.req_id % self.config.tuner_period == 0:
                self.df_log_reach = self.Reporter.enrich_logs(self.PID.df_log)
                changes, _ = self.Tuner.do_tune(self.df_log_reach)
                self.msg_diag = 'escape ' + ('%s' % (' '.join(['%s:%+.2f(%+.2f)' % (n, nv, nv-ov) for n, ov, nv in changes if abs(nv-ov) > 0.01]) if changes else 'no changes'))
            return

        self.cnt_miss=0
        self.cnt_hit+=1

        if self.config.do_party and self.PID.intercept_ready_rate(ROI)>=1:
            self.party = True

        eye_drone, q = self.Controller.get_position()
        roll, pitch, yaw = self.to_euler(q)

        cmd_hor, cmd_ver,cmd_fwd = self.PID.evaluate_cmds(ROI)
        if not ((self.PID.df_log_one is None) or (self.PID.df_log_one.empty)):
            self.PID.df_log_one['target_distance_m'] = (numpy.linalg.norm(numpy.array(target_current) - numpy.array(eye_drone))) if target_current is not None else numpy.nan
            self.PID.df_log_one['intercept_ready_rate'] = self.PID.intercept_ready_rate(ROI)

        velocity_lin,velocity_yaw_rad_per_sec = self.PID.evaluate_velocity_from_commands(yaw, self.config.cam_pitch_deg + pitch * 180.0 / numpy.pi, self.config.v_max, self.config.v_rpm_max, cmd_hor, cmd_ver, cmd_fwd)
        self.Controller.set_velocity(velocity_lin, [0.0, 0.0, velocity_yaw_rad_per_sec])
        self.search_left_right = +1 if cmd_hor >= 0 else -1

        self.Tuner.req_id += 1

        self.df_log_reach = self.Reporter.enrich_logs(self.PID.df_log)
        if self.Tuner.req_id % self.config.tuner_period == 0:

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
        v_z = -self.ver_dir_at_escape * self.config.v_max * 0.3
        self.Controller.set_velocity([0.0, 0.0, v_z], [0, 0, self.search_left_right * self.config.v_rpm_max * 2 * numpy.pi / 60])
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