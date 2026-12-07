import math
import numpy
import time
import pandas as pd
_VER_EDGE_TH    = 0.25   # |error_ver| above this → switch to fast alpha to prevent edge loss
_VER_EDGE_ALPHA = 0.20   # fast alpha when near edge (vs normal alpha_filter_ver ~0.06)
_HOR_EDGE_TH    = 0.25   # |error_hor| above this → fast alpha + boost
_HOR_EDGE_ALPHA = 0.20   # fast alpha for hor near edge
# ----------------------------------------------------------------------------------------------------------------------
class PID_Follow():
    def __init__(self, config,pid_params):
        self.name = "follow"
        self.update_config(config)

        self.pid_params = pid_params
        self.H = config.SITL_H
        self.W = config.SITL_W

        self.df_log_one = None
        self.df_log = pd.DataFrame([])
        self._log_buffer = []
        self._row_pending = None
        self.req_id = 0
        self.current_lap_id = 0
        self.time_prev = None
        self.init_pid_params()

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def init_pid_params(self):
        self.time_prev = None
        self.dt_raw = 0
        self.dt_log = 0

        self.kp = 1.0
        self.ki = 0.0
        self.kd = 0.0

        # --- per-axis filtered state (linear) ---
        self.error_filtered = numpy.zeros(3)  # [x, y, z]
        self.error_prev = numpy.zeros(3)
        self.integral = numpy.zeros(3)
        self.cmd_prev = numpy.zeros(3)  # for rate-of-change limiting

        # --- per-axis filtered state (angular) ---
        self.ang_error_filtered = numpy.zeros(3)
        self.ang_error_prev = numpy.zeros(3)
        self.ang_integral = numpy.zeros(3)
        self.ang_cmd_prev = numpy.zeros(3)

        # legacy dict kept for any external reader
        self.prev_error = {'x': 0.0, 'y': 0.0, 'z': 0.0}

        # --- tuning knobs (can be overridden after construction) ---
        self.alpha_filter_xy = 0.3  # error lowpass XY  (higher = faster response)
        self.alpha_filter_z = 0.5  # heavier smoothing on Z to reduce oscillation
        self.integral_max_xy = 0.5  # anti-windup for X / Y
        self.integral_max_z = 0.1  # anti-windup for Z (tight to avoid overshoot)
        self.integral_max_ang = 0.5
        self.brake_xy_min = 0.3   # floor on XY brake — drone keeps ≥30% speed through keypoints
        self.d_clip = 2.0  # derivative clamp  [error/s]
        self.max_d_cmd_xy = 40.0  # max cmd change rate XY [units/s]
        self.max_d_cmd_z = 50.0  # max cmd change rate Z  [units/s] softer
        self.z_priority_weight = 0.45 if self.meters_per_sec_max >= 13 else 0.7  # 0=no Z priority  1=full XY suppress when Z large
        self.kp_xy = self.kp  # convenience alias
        self.kp_z = self.kp  # * 0.75 # Z proportional gain � half of XY
        self.kd_z = 0.25  # Z derivative damps overshoot/undershoot
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def update_config(self, config):
        self.config = config
        self.tol_reach_dist_meters = self.config.tol_reach_dist_meters
        self.distance_meters_min = self.tol_reach_dist_meters * 2
        self.distance_meters_max = self.distance_meters_min * 2  # was *3: brake zone 4× tol instead of 6×

        self.meters_per_sec_max = self.config.v_max
        self.meters_per_sec_min = self.meters_per_sec_max / 3.0
        self.acceleration_meters_per_sec = self.meters_per_sec_min / 10.0

        self.tol_reach_dist_ang = 5 * numpy.pi / 180
        self.distance_ang_min = self.tol_reach_dist_ang * 1
        self.distance_ang_max = self.distance_ang_min * 3
        self.rpm_max = self.config.v_rpm_max
        self.rpm_min = self.rpm_max / 3.0

        self.rad_per_sec_max = self.rpm_max * 2 * numpy.pi / 60
        self.rad_per_sec_min = self.rpm_min * 2 * numpy.pi / 60

        # following at a distance: the camera gives the target's size in the frame, and size x distance is a constant
        # of the camera and the target (target_diag_px_m), so each distance below is also a size in pixels
        self.follow_distance_m = float(getattr(self.config, 'follow_distance_m', 30.0))
        self.follow_min_distance_m = float(getattr(self.config, 'follow_min_distance_m', 15.0))
        self.follow_max_distance_m = float(getattr(self.config, 'follow_max_distance_m', 60.0))
        self.target_diag_px_m = float(getattr(self.config, 'target_diag_px_m', 900.0))
        if not 0.0 < self.follow_min_distance_m < self.follow_distance_m < self.follow_max_distance_m:
            raise ValueError('the follow distances must be 0 < follow_min_distance_m < follow_distance_m < follow_max_distance_m')
        self.diag_follow = self.target_diag_px_m / self.follow_distance_m          # the size the drone keeps
        self.diag_min = self.target_diag_px_m / self.follow_min_distance_m         # larger than this: too near

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def quaternion_to_euler(self, q):
        x, y, z, w = q
        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        t2 = +2.0 * (w * y - z * x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw_z = math.atan2(t3, t4)
        pitch_y = math.asin(t2)
        roll_x = math.atan2(t0, t1)
        return numpy.array([roll_x, pitch_y, yaw_z])
    # ----------------------------------------------------------------------------------------------------------------------
    def evaluate_error_hor(self,ROI):
        center_X, center_Y = self.W / 2, self.H * 4 / 10
        target_ij = ((ROI[0] + ROI[2]) * 0.5, (ROI[1] + ROI[3]) * 0.5)
        return (target_ij[0] - center_X) / self.W
    # ----------------------------------------------------------------------------------------------------------------------
    def evaluate_error_ver(self,ROI):
        center_X, center_Y = self.W / 2, self.H * 4 / 10
        target_ij = ((ROI[0] + ROI[2]) * 0.5, (ROI[1] + ROI[3]) * 0.5)
        return (target_ij[1] - center_Y) / self.H
    # ----------------------------------------------------------------------------------------------------------------------
    def evaluate_error_fwd(self, ROI):
        w = (ROI[2] - ROI[0])
        h = (ROI[3] - ROI[1])
        diag = (w**2 + h**2) ** 0.5
        if self.pid_params.diag_filtered < 1.0:
            self.pid_params.diag_filtered = diag  # cold start: seed directly, skip filter lag
        else:
            self.pid_params.diag_filtered = (1.0 - self.pid_params.alpha_filter_fwd) * self.pid_params.diag_filtered + self.pid_params.alpha_filter_fwd * diag

        # plus: the target is beyond the follow distance (fly forward); minus: it is nearer (back away)
        return float(numpy.clip((self.diag_follow - self.pid_params.diag_filtered) / self.diag_follow, -1.0, 1.0))
    # ----------------------------------------------------------------------------------------------------------------------
    def distance_by_size(self, ROI):
        # metres to the target, read off its size in the frame
        diag = ((ROI[2] - ROI[0]) ** 2 + (ROI[3] - ROI[1]) ** 2) ** 0.5
        return self.target_diag_px_m / max(diag, 1e-6)
    # ----------------------------------------------------------------------------------------------------------------------
    def get_str_queue(self, queue):
        if len(queue) < 20:
            symb, n = '.', len(queue)
        else:
            symb, n = '*', len(queue) // 20
        res = ' ' + ''.join([symb] * n)
        return res
    # ----------------------------------------------------------------------------------------------------------------------
    def get_log(self, xyz_fact, xyz_plan, qdr_fact, qdr_plan, vxyz_plan):
        angular_error = (self.quaternion_to_euler(qdr_plan) - self.quaternion_to_euler(qdr_fact))
        angular_error = (angular_error + numpy.pi) % (2 * numpy.pi) - numpy.pi
        angular_error_deg = int(angular_error[2] * 180 / numpy.pi)

        return 'D:%.1f V:%.1f dA:%02d' % (numpy.linalg.norm(xyz_fact - xyz_plan), numpy.linalg.norm(vxyz_plan),angular_error_deg)

    # ----------------------------------------------------------------------------------------------------------------------
    def reset(self, lap_id=None):
        self.pid_params.error_hor_prev = 0.0
        self.pid_params.error_ver_prev = 0.0
        self.pid_params.error_fwd_prev = 0.0
        self.pid_params.error_hor_filtered = 0.0
        self.pid_params.error_ver_filtered = 0.0
        self.pid_params.error_fwd_filtered = 0.0
        self.pid_params.diag_filtered = 0.0

        self.pid_params.cmd_hor_prev = 0.0
        self.pid_params.cmd_ver_prev = 0.0
        self.pid_params.cmd_fwd_prev = 0.0

        self.pid_params.integral_hor = 0.0
        self.pid_params.integral_ver = 0.0
        self.pid_params.integral_fwd = 0.0

        self.time_prev = None
        if lap_id is not None:
            self.current_lap_id = lap_id
        return

    # ----------------------------------------------------------------------------------------------------------------------
    def reset_log(self):
        self.req_id = 0
        self.current_lap_id = 0
        self._log_buffer = []
        self._row_pending = None
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def evaluate_cmds(self, ROI, pitch_rad=0.0, dist_xy=None):

        error_hor = self.evaluate_error_hor(ROI)
        error_ver = self.evaluate_error_ver(ROI)
        error_fwd = self.evaluate_error_fwd(ROI)

        now = time.time()
        if self.time_prev is None:
            self.time_prev = now
            return 0.0, 0.0, 0.0

        dt_raw = max(1e-3, now - self.time_prev)
        dt = min(dt_raw, 0.05)

        alpha_ver_base = getattr(self.pid_params, 'alpha_filter_ver', self.pid_params.alpha_filter)
        alpha_ver = _VER_EDGE_ALPHA if abs(error_ver) > _VER_EDGE_TH else alpha_ver_base
        alpha_hor_base = getattr(self.pid_params, 'alpha_filter_hor', self.pid_params.alpha_filter)
        alpha_hor = _HOR_EDGE_ALPHA if abs(error_hor) > _HOR_EDGE_TH else alpha_hor_base
        self.pid_params.error_hor_filtered = (1.0 - alpha_hor) * self.pid_params.error_hor_filtered + alpha_hor * error_hor
        self.pid_params.error_ver_filtered = (1.0 - alpha_ver) * self.pid_params.error_ver_filtered + alpha_ver                * (error_ver)
        self.pid_params.error_fwd_filtered = (1.0 - self.pid_params.alpha_filter_fwd) * self.pid_params.error_fwd_filtered + self.pid_params.alpha_filter_fwd * (error_fwd)

        d_error_hor = self.pid_params.error_hor_filtered - self.pid_params.error_hor_prev
        d_error_ver = self.pid_params.error_ver_filtered - self.pid_params.error_ver_prev
        d_error_fwd = self.pid_params.error_fwd_filtered - self.pid_params.error_fwd_prev

        if dt_raw > 0.5:
            d_error_hor, d_error_ver, d_error_fwd = (0.0, 0.0, 0.0)
            self.pid_params.integral_hor = 0.0
            self.pid_params.integral_ver = 0.0
            self.pid_params.integral_fwd = 0.0

        cmd_hor, cmd_ver, cmd_fwd = 0.0, 0.0, 0.0

        if abs(self.pid_params.error_hor_filtered) > self.pid_params.PID_tol_hor:
            self.pid_params.integral_hor += self.pid_params.error_hor_filtered * dt
            self.pid_params.integral_hor = numpy.clip(self.pid_params.integral_hor, -self.pid_params.integral_max_hor, self.pid_params.integral_max_hor)
            cmd_hor = (self.pid_params.PID_kp_hor * self.pid_params.error_hor_filtered +self.pid_params.PID_ki_hor * self.pid_params.integral_hor +self.pid_params.PID_kd_hor * numpy.clip(d_error_hor / dt, -1.0, 1.0))
        else:
            self.pid_params.integral_hor *= 0.95
            cmd_hor = self.pid_params.PID_ki_hor * self.pid_params.integral_hor

        if abs(self.pid_params.error_ver_filtered) > self.pid_params.PID_tol_ver:
            self.pid_params.integral_ver += self.pid_params.error_ver_filtered * dt
            self.pid_params.integral_ver = numpy.clip(self.pid_params.integral_ver, -self.pid_params.integral_max_ver, self.pid_params.integral_max_ver)
            cmd_ver = (self.pid_params.PID_kp_ver * self.pid_params.error_ver_filtered + self.pid_params.PID_ki_ver * self.pid_params.integral_ver + self.pid_params.PID_kd_ver * numpy.clip(d_error_ver / dt, -1.0, 1.0))
        else:
            self.pid_params.integral_ver *= 0.95
            cmd_ver = self.pid_params.PID_ki_ver * self.pid_params.integral_ver

        if abs(self.pid_params.error_fwd_filtered) > self.pid_params.PID_tol_fwd:
            self.pid_params.integral_fwd += self.pid_params.error_fwd_filtered * dt
            self.pid_params.integral_fwd = numpy.clip(self.pid_params.integral_fwd, -self.pid_params.integral_max_fwd, self.pid_params.integral_max_fwd)
            cmd_fwd = (self.pid_params.PID_kp_fwd * self.pid_params.error_fwd_filtered + self.pid_params.PID_ki_fwd * self.pid_params.integral_fwd + self.pid_params.PID_kd_fwd * numpy.clip(d_error_fwd / dt, -1.0, 1.0))
        else:
            self.pid_params.integral_fwd = 0.0

        # real-time escape boost: scale cmd magnitude AND ramp rate up to 2× near edge
        hor_abs = abs(self.pid_params.error_hor_filtered)
        hor_edge_ratio = float(numpy.clip((hor_abs - _HOR_EDGE_TH) / (0.5 - _HOR_EDGE_TH), 0.0, 1.0)) if hor_abs > _HOR_EDGE_TH else 0.0
        if hor_edge_ratio > 0.0:
            cmd_hor *= 1.0 + hor_edge_ratio

        ver_abs = abs(self.pid_params.error_ver_filtered)
        ver_edge_ratio = float(numpy.clip((ver_abs - _VER_EDGE_TH) / (0.5 - _VER_EDGE_TH), 0.0, 1.0)) if ver_abs > _VER_EDGE_TH else 0.0
        if ver_edge_ratio > 0.0:
            cmd_ver *= 1.0 + ver_edge_ratio

        max_d_hor_eff = self.pid_params.max_d_hor * (1.0 + hor_edge_ratio)
        if cmd_hor * self.pid_params.cmd_hor_prev < -1e-6 and abs(self.pid_params.cmd_hor_prev) > 0.1:
            max_d_hor_eff *= 5.0  # fast unwind: correction achieved, allow rapid reversal
        cmd_hor = numpy.clip(cmd_hor, self.pid_params.cmd_hor_prev - max_d_hor_eff * dt, self.pid_params.cmd_hor_prev + max_d_hor_eff * dt)

        max_d_ver_eff = self.pid_params.max_d_ver * (1.0 + ver_edge_ratio)
        if cmd_ver * self.pid_params.cmd_ver_prev < -1e-6 and abs(self.pid_params.cmd_ver_prev) > 0.1:
            max_d_ver_eff *= 5.0  # fast unwind: correction achieved, allow rapid reversal
        cmd_ver = numpy.clip(cmd_ver, self.pid_params.cmd_ver_prev - max_d_ver_eff * dt, self.pid_params.cmd_ver_prev + max_d_ver_eff * dt)

        # no flying forward while the target is near an edge of the frame: re-center first (backing away is not slowed)
        edge_suppress  = max(ver_edge_ratio, hor_edge_ratio)
        if cmd_fwd > 0.0:
            cmd_fwd   *= max(0.0, 1.0 - edge_suppress * 0.8)
        max_d_fwd_down = self.pid_params.max_d_fwd * (1.0 + edge_suppress * 3.0)  # drop fwd speed quickly
        max_d_fwd_up   = self.pid_params.max_d_fwd * max(0.1, 1.0 - edge_suppress)  # slow ramp-up while edge active
        cmd_fwd = numpy.clip(cmd_fwd, self.pid_params.cmd_fwd_prev - max_d_fwd_down * dt, self.pid_params.cmd_fwd_prev + max_d_fwd_up * dt)

        cmd_hor = numpy.clip(cmd_hor, -1.0, 1.0)
        cmd_ver = numpy.clip(cmd_ver, -1.0, 1.0)
        cmd_fwd = numpy.clip(cmd_fwd, -1.0, 1.0)

        # the minimum distance, by the unfiltered size of this very frame: nearer than it the drone only backs away,
        # at full speed, whatever the gains and the rate limits say
        if ((ROI[2] - ROI[0]) ** 2 + (ROI[3] - ROI[1]) ** 2) ** 0.5 >= self.diag_min:
            cmd_fwd = -1.0

        self.pid_params.cmd_hor_prev = cmd_hor
        self.pid_params.cmd_ver_prev = cmd_ver
        self.pid_params.cmd_fwd_prev = cmd_fwd

        self.pid_params.error_hor_prev = self.pid_params.error_hor_filtered
        self.pid_params.error_ver_prev = self.pid_params.error_ver_filtered
        self.pid_params.error_fwd_prev = self.pid_params.error_fwd_filtered

        self.time_prev = now
        self._row_pending = {'id': self.req_id, 'time': pd.Timestamp.now().strftime("%H:%M:%S.%f")[:-4],
                             'dt_raw': dt_raw, 'dt': dt,
                             'diag_filtered': self.pid_params.diag_filtered,
                             'error_hor': self.pid_params.error_hor_filtered,
                             'error_ver': self.pid_params.error_ver_filtered,
                             'error_ver_raw': error_ver,
                             'error_ver_desired': 0.0,
                             'pitch_rad': pitch_rad,
                             'error_fwd': self.pid_params.error_fwd_filtered,
                             'integral_hor': self.pid_params.integral_hor,
                             'integral_ver': self.pid_params.integral_ver,
                             'integral_fwd': self.pid_params.integral_fwd,
                             'd_error_hor': d_error_hor, 'd_error_ver': d_error_ver, 'd_error_fwd': d_error_fwd,
                             'cmd_hor': cmd_hor, 'cmd_ver': cmd_ver, 'cmd_fwd': cmd_fwd,
                             'set_velocity_XY': 0.0, 'set_velocity_Z': 0.0, 'set_velocity_yaw': 0.0,
                             'PID_kp_fwd': self.pid_params.PID_kp_fwd,
                             'PID_kp_hor': self.pid_params.PID_kp_hor,
                             'PID_kp_ver': self.pid_params.PID_kp_ver,
                             'PID_ki_fwd': self.pid_params.PID_ki_fwd,
                             'PID_ki_hor': self.pid_params.PID_ki_hor,
                             'PID_ki_ver': self.pid_params.PID_ki_ver,
                             'PID_kd_fwd': self.pid_params.PID_kd_fwd,
                             'PID_kd_hor': self.pid_params.PID_kd_hor,
                             'PID_kd_ver': self.pid_params.PID_kd_ver,
                             'alpha_filter_fwd': self.pid_params.alpha_filter_fwd,
                             'alpha_filter_hor': getattr(self.pid_params, 'alpha_filter_hor', self.pid_params.alpha_filter),
                             'alpha_filter_ver': getattr(self.pid_params, 'alpha_filter_ver', self.pid_params.alpha_filter),
                             'integral_max_fwd': self.pid_params.integral_max_fwd,
                             'integral_max_hor': self.pid_params.integral_max_hor,
                             'integral_max_ver': self.pid_params.integral_max_ver,
                             'max_d_fwd': self.pid_params.max_d_fwd,
                             'max_d_hor': self.pid_params.max_d_hor,
                             'max_d_ver': self.pid_params.max_d_ver,
                             'is_escape': 0, 'lap_id': self.current_lap_id,
                             'party': int(getattr(self.pid_params, 'party', False))}
        self.req_id += 1

        return cmd_hor, cmd_ver, cmd_fwd
    # ----------------------------------------------------------------------------------------------------------------------
    def log_escape_frame(self):
        nan = float('nan')
        self._log_buffer.append({'id': self.req_id, 'time': pd.Timestamp.now().strftime("%H:%M:%S.%f")[:-4],
                                 'dt_raw': nan, 'dt': nan, 'diag_filtered': nan,
                                 'error_hor': nan, 'error_ver': nan, 'error_ver_raw': nan, 'error_ver_desired': nan, 'pitch_rad': nan, 'error_fwd': nan,
                                 'integral_hor': nan, 'integral_ver': nan, 'integral_fwd': nan,
                                 'd_error_hor': nan, 'd_error_ver': nan, 'd_error_fwd': nan,
                                 'cmd_hor': 0.0, 'cmd_ver': 0.0, 'cmd_fwd': 0.0,
                                 'set_velocity_XY': 0.0, 'set_velocity_Z': 0.0, 'set_velocity_yaw': 0.0,
                                 'PID_kp_fwd': self.pid_params.PID_kp_fwd,
                                 'PID_kp_hor': self.pid_params.PID_kp_hor,
                                 'PID_kp_ver': self.pid_params.PID_kp_ver,
                                 'is_escape': 1, 'lap_id': self.current_lap_id,
                                 'party': int(getattr(self.pid_params, 'party', False))})
        self.req_id += 1
    # ----------------------------------------------------------------------------------------------------------------------
    def log_search_frame(self, v_x, v_y, v_z, yaw_rate):
        nan = float('nan')
        v_max = self.config.v_max
        xy_vel = (v_x**2 + v_y**2)**0.5
        self._log_buffer.append({'id': self.req_id, 'time': pd.Timestamp.now().strftime("%H:%M:%S.%f")[:-4],
                                 'dt_raw': nan, 'dt': nan, 'diag_filtered': nan,
                                 'error_hor': nan, 'error_ver': nan, 'error_ver_raw': nan, 'error_ver_desired': nan, 'pitch_rad': nan, 'error_fwd': nan,
                                 'integral_hor': nan, 'integral_ver': nan, 'integral_fwd': nan,
                                 'd_error_hor': nan, 'd_error_ver': nan, 'd_error_fwd': nan,
                                 'cmd_hor': 0.0, 'cmd_ver': 0.0, 'cmd_fwd': 0.0,
                                 'set_velocity_XY': float(xy_vel / v_max) if v_max > 0 else 0.0,
                                 'set_velocity_Z': float(v_z),
                                 'set_velocity_yaw': float(yaw_rate),
                                 'PID_kp_fwd': self.pid_params.PID_kp_fwd,
                                 'PID_kp_hor': self.pid_params.PID_kp_hor,
                                 'PID_kp_ver': self.pid_params.PID_kp_ver,
                                 'is_escape': 1, 'lap_id': self.current_lap_id,
                                 'party': int(getattr(self.pid_params, 'party', False))})
        self.req_id += 1
    # --------------------------------------------------------------------------------------------------------
    def evaluate_velocity_from_commands(self, yaw, pitch, v_max, v_rpm_max, cmd_hor, cmd_ver, cmd_fwd):

        theta = pitch * numpy.pi / 180.0
        cos_t = float(numpy.cos(theta))

        xy_cmd = cmd_fwd                          # along the nose, plus forward and minus back — no pitch cross-coupling
        z_cmd  = -cmd_ver / max(cos_t, 0.50)      # Z only; 1/cos_t compensates pitch-foreshortened efficiency

        velocity_lin = v_max * numpy.array([xy_cmd * numpy.cos(yaw),
                                             xy_cmd * numpy.sin(yaw),
                                             z_cmd])

        velocity_yaw_rad_per_sec = cmd_hor * v_rpm_max * 2 * numpy.pi / 60

        if self._row_pending is not None:
            self._row_pending['set_velocity_XY'] = float(numpy.linalg.norm(velocity_lin[:2]) / v_max)
            self._row_pending['set_velocity_Z'] = float(velocity_lin[2])
            self._row_pending['set_velocity_yaw'] = float(velocity_yaw_rad_per_sec)
            self._log_buffer.append(self._row_pending)
            self._row_pending = None

        return velocity_lin, velocity_yaw_rad_per_sec
    # ----------------------------------------------------------------------------------------------------------------------
    def compute_scale_factor_meters_per_sec(self, distance_to_target):
        scale_factor = self.meters_per_sec_min + ( numpy.linalg.norm(distance_to_target) - self.distance_meters_min) / ( (self.distance_meters_max - self.distance_meters_min) * (self.meters_per_sec_max - self.meters_per_sec_min) + 1e-4)
        return numpy.clip(scale_factor, self.meters_per_sec_min, self.meters_per_sec_max)
    # ------------------------------------------------------------------------------------------------------------------
    def compute_scale_factor_rad_per_sec(self, distance_angular):
        scale_factor = self.rad_per_sec_min + numpy.linalg.norm(distance_angular) / ( self.distance_ang_max - self.distance_ang_min) * (self.rad_per_sec_max - self.rad_per_sec_min)
        return numpy.clip(scale_factor, self.rad_per_sec_min, self.rad_per_sec_max)
    # ------------------------------------------------------------------------------------------------------------------
    def _get_dt(self):
        """Return (dt_raw, dt_clamped, reset_needed). Advances self.time_prev."""
        now = time.time()
        if self.time_prev is None:
            self.time_prev = now
            return 0.0, 0.0, True
        dt_raw = now - self.time_prev
        self.time_prev = now
        reset = dt_raw > 0.5             # gap too large  treat as cold start
        dt    = numpy.clip(dt_raw, 1e-3, 0.05)
        self.dt_log = dt
        self.dt_raw = dt_raw
        return dt_raw, dt, reset

    # ----------------------------------------------------------------------------------------------------------------------
    def compute_linear_velocity_PID(self, error):
        dt_raw, dt, reset = self._get_dt()
        if reset:
            self.error_filtered = error.copy()
            self.error_prev     = error.copy()
            self.integral[:]    = 0.0
            self.cmd_prev[:]    = 0.0
            return numpy.zeros(3)

        self.error_filtered[0] = ((1.0 - self.alpha_filter_xy) * self.error_filtered[0] +self.alpha_filter_xy * error[0])
        self.error_filtered[1] = ((1.0 - self.alpha_filter_xy) * self.error_filtered[1] +self.alpha_filter_xy * error[1])
        self.error_filtered[2] = ((1.0 - self.alpha_filter_z) * self.error_filtered[2] + self.alpha_filter_z * error[2])

        d_error = self.error_filtered - self.error_prev
        self.d_error_log = d_error

        # ---- 2. integral + anti-windup ----
        i_max = numpy.array([self.integral_max_xy, self.integral_max_xy, self.integral_max_z])
        self.integral += self.error_filtered * dt
        self.integral  = numpy.clip(self.integral, -i_max, i_max)

        # ---- 3. derivative (clamped) ----
        d_term = numpy.clip(d_error / dt, -self.d_clip, self.d_clip)

        # ---- 4. raw PID output per-axis gains for Z ----
        cmd = numpy.array([
            self.kp_xy * self.error_filtered[0] + self.ki * self.integral[0] + self.kd   * d_term[0],
            self.kp_xy * self.error_filtered[1] + self.ki * self.integral[1] + self.kd   * d_term[1],
            self.kp_z  * self.error_filtered[2] + self.ki * self.integral[2] + self.kd_z * d_term[2],
        ])

        # ---- 5. brake: XY slows as we approach the waypoint ----
        dist_xy  = numpy.linalg.norm(error[:2])
        brake_xy = numpy.clip(dist_xy / (self.distance_meters_max + 1e-4), self.brake_xy_min, 1.0)
        self.brake_fwd_log = brake_xy

        # ---- 6. Z priority: suppress XY while Z error is significant ----
        z_err_norm = numpy.clip(abs(error[2]) / (self.distance_meters_max + 1e-4),0.0, 1.0)
        z_priority = 1.0 - self.z_priority_weight * z_err_norm  # [1-w .. 1.0]
        xy_scale   = brake_xy * z_priority                      # combined XY scalar

        # ---- 7. build velocity: XY braked, Z also braked (prevents fly-through) ----
        dist_z   = abs(error[2])
        brake_z  = numpy.clip(dist_z / (self.distance_meters_max + 1e-4), 0.0, 1.0)
        vz_min   = self.meters_per_sec_min if dist_z > self.tol_reach_dist_meters else 0.0

        xy_dir = cmd[:2] / (numpy.linalg.norm(cmd[:2]) + 1e-4)
        z_dir  = numpy.sign(cmd[2]) if abs(cmd[2]) > 1e-6 else 0.0
        vxy_mag = numpy.clip(numpy.linalg.norm(cmd[:2]),0.0,self.meters_per_sec_max * xy_scale)
        vz_mag  = numpy.clip(abs(cmd[2]),vz_min * brake_z,self.meters_per_sec_max * brake_z)     # Z: braked envelope same as XY
        vxyz_plan = numpy.array([xy_dir[0] * vxy_mag,xy_dir[1] * vxy_mag,z_dir     * vz_mag,])

        # ---- 8. per-axis rate-of-change limiter ----
        max_d = numpy.array([self.max_d_cmd_xy, self.max_d_cmd_xy, self.max_d_cmd_z])
        vxyz_plan = numpy.clip(vxyz_plan,self.cmd_prev - max_d * dt,self.cmd_prev + max_d * dt)

        # ---- bookkeeping ----
        self.cmd_prev   = vxyz_plan.copy()
        self.error_prev = self.error_filtered.copy()
        self.prev_error = {'x': error[0], 'y': error[1], 'z': error[2]}  # legacy

        return vxyz_plan
    # ------------------------------------------------------------------------------------------------------------------
    def compute_angular_velocity_PID(self, angular_error):
        dt_raw, dt, reset = self._get_dt()
        if reset:
            self.ang_error_filtered = angular_error.copy()
            self.ang_error_prev     = angular_error.copy()
            self.ang_integral[:]    = 0.0
            self.ang_cmd_prev[:]    = 0.0

        self.ang_error_filtered = ((1.0 - self.alpha_filter_xy) * self.ang_error_filtered + self.alpha_filter_xy * angular_error)
        d_ang_error = self.ang_error_filtered - self.ang_error_prev
        self.d_ang_error_log = d_ang_error
        self.ang_integral += self.ang_error_filtered * dt
        self.ang_integral  = numpy.clip(self.ang_integral,-self.integral_max_ang, self.integral_max_ang)

        d_term = numpy.clip(d_ang_error / dt, -self.d_clip, self.d_clip)
        cmd_ang = (self.kp * self.ang_error_filtered + self.ki * self.ang_integral + self.kd * d_term)
        scale     = self.compute_scale_factor_rad_per_sec(self.ang_error_filtered)
        norm      = numpy.linalg.norm(cmd_ang)
        axyz_plan = scale * cmd_ang / (norm + 1e-4)
        axyz_plan = numpy.clip(axyz_plan,self.ang_cmd_prev - self.max_d_cmd_xy * dt,self.ang_cmd_prev + self.max_d_cmd_xy * dt)
        self.ang_cmd_prev   = axyz_plan.copy()
        self.ang_error_prev = self.ang_error_filtered.copy()
        return axyz_plan
    # ----------------------------------------------------------------------------------------------------------------------
    def process_queue(self, xyz_fact, xyz_plan, qdr_fact, qdr_plan,queue_positions, queue_positions_xyz):
        if len(queue_positions) == 0:
            return ''
        delta_dist_meters = numpy.linalg.norm(xyz_fact - xyz_plan)

        if delta_dist_meters < self.tol_reach_dist_meters:
            queue_positions.pop(0)

        xyz_error = numpy.array(xyz_plan - xyz_fact)
        angular_error = (self.quaternion_to_euler(qdr_plan) - self.quaternion_to_euler(qdr_fact))
        angular_error = (angular_error + numpy.pi) % (2 * numpy.pi) - numpy.pi

        vxyz_plan = self.compute_linear_velocity_PID(xyz_error)
        axyz_plan = self.compute_angular_velocity_PID(angular_error)

        self.message_log = (self.get_log(xyz_fact, xyz_plan, qdr_fact, qdr_plan, vxyz_plan) + self.get_str_queue(queue_positions))

        return vxyz_plan, axyz_plan
    # ----------------------------------------------------------------------------------------------------------------------
