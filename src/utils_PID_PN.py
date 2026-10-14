import math
import numpy
import time
import pandas as pd
from typing import Tuple, Dict, Any, Optional

# ----------------------------------------------------------------------------------------------------------------------
# Proportional Navigation (PN) Pursuit Controller
# ----------------------------------------------------------------------------------------------------------------------
class PN_Follow:
    """
    True Proportional Navigation (PN) guidance law for UAV target pursuit.
    Calculates velocity vector setpoints proportional to the Line-of-Sight (LOS) 
    rotation rate and closing velocity vector to intercept targets moving at high speeds (10+ m/s).
    """

    def __init__(self, config, pid_params):
        self.name = "proportional_navigation"
        self.config = config
        self.pid_params = pid_params

        self.H = config.SITL_H
        self.W = config.SITL_W

        self.df_log = pd.DataFrame([])
        self._log_buffer = []
        self._row_pending = None
        self.req_id = 0
        self.current_lap_id = 0
        self.time_prev = None
        self.th_diag = (self.config.SITL_H ** 2 + self.config.SITL_W ** 2) ** 0.5

        # Navigation Constant N (typically 3.0 to 5.0 in missile & UAV PN guidance)
        self.N_nav = getattr(pid_params, 'N_nav', 4.0)
        self.tol_hit_dist_meters = getattr(config, 'tol_hit_dist_meters', 3.0)

        self.init_pn_params()

    def init_pn_params(self):
        self.time_prev = None
        self.dt_raw = 0
        self.dt_log = 0

        self.error_hor_prev = 0.0
        self.error_ver_prev = 0.0
        self.error_fwd_prev = 0.0

        self.cmd_hor_prev = 0.0
        self.cmd_ver_prev = 0.0
        self.cmd_fwd_prev = 0.0

        self.alpha_filter = getattr(self.pid_params, 'alpha_filter', 0.20)
        self.alpha_filter_fwd = getattr(self.pid_params, 'alpha_filter_fwd', 0.15)

        self.error_hor_filtered = 0.0
        self.error_ver_filtered = 0.0
        self.error_fwd_filtered = 0.0

        # Legacy 3D PID queue support
        self.kp = 1.0
        self.ki = 0.0
        self.kd = 0.0
        self.error_filtered = numpy.zeros(3)
        self.error_prev = numpy.zeros(3)
        self.integral = numpy.zeros(3)
        self.cmd_prev = numpy.zeros(3)

        self.ang_error_filtered = numpy.zeros(3)
        self.ang_error_prev = numpy.zeros(3)
        self.ang_integral = numpy.zeros(3)
        self.ang_cmd_prev = numpy.zeros(3)

    def update_config(self, config):
        self.config = config
        self.meters_per_sec_max = getattr(self.config, 'v_max', 25.0)
        self.rpm_max = getattr(self.config, 'v_rpm_max', 6.0)

    def reset(self, lap_id=0):
        self.current_lap_id = lap_id
        self.init_pn_params()

    def reset_log(self):
        self._log_buffer = []
        self.df_log = pd.DataFrame([])

    def log_escape_frame(self):
        nan = float('nan')
        self._log_buffer.append({
            'id': self.req_id, 'time': pd.Timestamp.now().strftime("%H:%M:%S.%f")[:-4],
            'dt_raw': nan, 'dt': nan, 'diag_filtered': nan,
            'error_hor': nan, 'error_ver': nan, 'error_ver_raw': nan, 'error_ver_desired': nan, 'pitch_rad': nan, 'error_fwd': nan,
            'integral_hor': nan, 'integral_ver': nan, 'integral_fwd': nan,
            'd_error_hor': nan, 'd_error_ver': nan, 'd_error_fwd': nan,
            'cmd_hor': 0.0, 'cmd_ver': 0.0, 'cmd_fwd': 0.0,
            'PID_kp_fwd': getattr(self.pid_params, 'PID_kp_fwd', 1.5),
            'PID_kp_hor': getattr(self.pid_params, 'PID_kp_hor', 1.2),
            'PID_kp_ver': getattr(self.pid_params, 'PID_kp_ver', 1.2),
            'is_escape': 1, 'lap_id': self.current_lap_id,
            'party': int(getattr(self.pid_params, 'party', False))
        })
        self.req_id += 1

    def log_search_frame(self, v_x, v_y, v_z, yaw_rate):
        nan = float('nan')
        v_max = self.config.v_max
        xy_vel = (v_x**2 + v_y**2)**0.5
        self._log_buffer.append({
            'id': self.req_id, 'time': pd.Timestamp.now().strftime("%H:%M:%S.%f")[:-4],
            'dt_raw': nan, 'dt': nan, 'diag_filtered': nan,
            'error_hor': nan, 'error_ver': nan, 'error_ver_raw': nan, 'error_ver_desired': nan, 'pitch_rad': nan, 'error_fwd': nan,
            'integral_hor': nan, 'integral_ver': nan, 'integral_fwd': nan,
            'd_error_hor': nan, 'd_error_ver': nan, 'd_error_fwd': nan,
            'cmd_hor': 0.0, 'cmd_ver': 0.0, 'cmd_fwd': 0.0,
            'set_velocity_XY': float(xy_vel / v_max) if v_max > 0 else 0.0,
            'set_velocity_Z': float(v_z),
            'set_velocity_yaw': float(yaw_rate),
            'PID_kp_fwd': getattr(self.pid_params, 'PID_kp_fwd', 1.5),
            'PID_kp_hor': getattr(self.pid_params, 'PID_kp_hor', 1.2),
            'PID_kp_ver': getattr(self.pid_params, 'PID_kp_ver', 1.2),
            'is_search': 1, 'lap_id': self.current_lap_id,
            'party': int(getattr(self.pid_params, 'party', False))
        })
        self.req_id += 1

    def intercept_ready_rate(self, ROI) -> float:
        if ROI is None or len(ROI) < 4:
            return 0.0
        x1, y1, x2, y2 = ROI[:4]
        cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        w_box, h_box = (x2 - x1), (y2 - y1)

        err_x = abs(cx - self.W / 2.0) / (self.W / 2.0)
        err_y = abs(cy - self.H / 2.0) / (self.H / 2.0)
        diag = (w_box**2 + h_box**2)**0.5

        th_started = getattr(self.pid_params, 'th_intercept_started', 0.05)
        th_complete = getattr(self.pid_params, 'th_intercept_complete', 0.25)
        norm_size = diag / self.th_diag

        if norm_size >= th_complete and err_x < 0.25 and err_y < 0.25:
            return 1.0
        elif norm_size >= th_started:
            return float((norm_size - th_started) / (th_complete - th_started))
        return 0.0

    def evaluate_cmds(self, ROI, pitch_rad=0.0, dist_xy=50.0) -> Tuple[float, float, float]:
        """
        Computes Proportional Navigation (PN) guidance commands:
        cmd_hor, cmd_ver, cmd_fwd based on relative Line-of-Sight rotation rates.
        """
        t_curr = time.time()
        if self.time_prev is None:
            dt = 0.05
        else:
            dt = max(0.005, min(0.1, t_curr - self.time_prev))
        self.time_prev = t_curr

        if ROI is None or len(ROI) < 4:
            return self.cmd_hor_prev, self.cmd_ver_prev, self.cmd_fwd_prev

        x1, y1, x2, y2 = ROI[:4]
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        diag = ((x2 - x1)**2 + (y2 - y1)**2)**0.5

        ver_bias = getattr(self.pid_params, 'ver_bias', 0.0)
        error_hor_raw = (cx - self.W / 2.0) / (self.W / 2.0)
        error_ver_raw = (cy - self.H / 2.0) / (self.H / 2.0) - ver_bias
        error_fwd_raw = max(0.1, 1.0 - (diag / self.th_diag) * 2.0)

        # Filtered errors
        a = getattr(self.pid_params, 'alpha_filter', 0.20)
        a_fwd = getattr(self.pid_params, 'alpha_filter_fwd', 0.15)

        self.error_hor_filtered += a * (error_hor_raw - self.error_hor_filtered)
        self.error_ver_filtered += a * (error_ver_raw - self.error_ver_filtered)
        self.error_fwd_filtered += a_fwd * (error_fwd_raw - self.error_fwd_filtered)

        # LOS Angular Velocity Derivatives (d_LOS / dt)
        d_error_hor = (self.error_hor_filtered - self.error_hor_prev) / dt
        d_error_ver = (self.error_ver_filtered - self.error_ver_prev) / dt

        self.error_hor_prev = self.error_hor_filtered
        self.error_ver_prev = self.error_ver_filtered
        self.error_fwd_prev = self.error_fwd_filtered

        # Proportional Navigation (PN) Law Guidance Formula
        kp_hor = getattr(self.pid_params, 'PID_kp_hor', 1.2)
        kp_ver = getattr(self.pid_params, 'PID_kp_ver', 1.2)
        kp_fwd = getattr(self.pid_params, 'PID_kp_fwd', 1.8)

        # PN Guidance commands: Line-of-sight Proportional + Navigation Constant * LOS_rate
        N = getattr(self.pid_params, 'N_nav', 4.5)

        cmd_hor = kp_hor * self.error_hor_filtered + N * d_error_hor
        cmd_ver = kp_ver * self.error_ver_filtered + N * d_error_ver

        # Full forward pursuit command (unthrottled for PN guidance)
        cmd_fwd = float(numpy.clip(0.8 + kp_fwd * self.error_fwd_filtered * 0.4, 0.6, 1.2))

        # Command limits
        cmd_hor = float(numpy.clip(cmd_hor, -1.0, 1.0))
        cmd_ver = float(numpy.clip(cmd_ver, -1.0, 1.0))

        self.cmd_hor_prev = cmd_hor
        self.cmd_ver_prev = cmd_ver
        self.cmd_fwd_prev = cmd_fwd

        # Log row
        max_d_hor = getattr(self.pid_params, 'max_d_hor', 2.0)
        max_d_ver = getattr(self.pid_params, 'max_d_ver', 2.0)
        max_d_fwd = getattr(self.pid_params, 'max_d_fwd', 3.0)

        row = {
            'id': self.req_id,
            'time': pd.Timestamp.now().strftime("%H:%M:%S.%f")[:-4],
            'dt_raw': dt,
            'dt': dt,
            'lap_id': self.current_lap_id,
            'diag_filtered': diag,
            'error_hor': self.error_hor_filtered,
            'error_ver': self.error_ver_filtered,
            'error_ver_raw': error_ver_raw,
            'error_ver_desired': 0.0,
            'pitch_rad': pitch_rad,
            'error_fwd': self.error_fwd_filtered,
            'integral_hor': 0.0,
            'integral_ver': 0.0,
            'integral_fwd': 0.0,
            'd_error_hor': d_error_hor,
            'd_error_ver': d_error_ver,
            'd_error_fwd': 0.0,
            'cmd_hor': cmd_hor,
            'cmd_ver': cmd_ver,
            'cmd_fwd': cmd_fwd,
            'set_velocity_XY': 0.0,
            'set_velocity_Z': 0.0,
            'set_velocity_yaw': 0.0,
            'PID_kp_fwd': kp_fwd,
            'PID_kp_hor': kp_hor,
            'PID_kp_ver': kp_ver,
            'PID_ki_fwd': 0.0,
            'PID_ki_hor': 0.0,
            'PID_ki_ver': 0.0,
            'PID_kd_fwd': 0.0,
            'PID_kd_hor': N,
            'PID_kd_ver': N,
            'alpha_filter_fwd': a_fwd,
            'alpha_filter_hor': a,
            'alpha_filter_ver': a,
            'integral_max_fwd': 0.1,
            'integral_max_hor': 0.3,
            'integral_max_ver': 0.3,
            'max_d_fwd': max_d_fwd,
            'max_d_hor': max_d_hor,
            'max_d_ver': max_d_ver,
            'state_hor': 'ok',
            'state_ver': 'ok',
            'state_fwd': 'ok',
            'centering_misaligned': False,
            'cmd_sat_hor': abs(cmd_hor),
            'cmd_sat_ver': abs(cmd_ver),
            'cmd_sat_fwd': cmd_fwd
        }
        self.req_id += 1
        self._row_pending = row

        return cmd_hor, cmd_ver, cmd_fwd

    def evaluate_velocity_from_commands(self, yaw_rad, cam_pitch_deg, v_max, v_rpm_max, cmd_hor, cmd_ver, cmd_fwd):
        """
        Converts PN control commands to 3D linear velocity setpoints (m/s) and angular yaw rate (rad/s).
        """
        xy_cmd = cmd_fwd
        cos_pitch = max(0.50, math.cos(math.radians(cam_pitch_deg)))
        z_cmd = -cmd_ver / cos_pitch

        # Clamp vertical velocity to max 3.0 m/s to prevent altitude oscillation
        vz = numpy.clip(z_cmd * (v_max / 4.0), -3.0, 3.0)
        v_forward = xy_cmd * v_max

        velocity_lin = numpy.array([
            v_forward * math.cos(yaw_rad),
            v_forward * math.sin(yaw_rad),
            vz
        ])

        velocity_yaw_rad_per_sec = cmd_hor * v_rpm_max * 2.0 * math.pi / 60.0

        if self._row_pending is not None:
            self._row_pending['set_velocity_XY'] = float(numpy.linalg.norm(velocity_lin[:2]) / v_max) if v_max > 0 else 0.0
            self._row_pending['set_velocity_Z'] = float(velocity_lin[2])
            self._row_pending['set_velocity_yaw'] = float(velocity_yaw_rad_per_sec)
            self._log_buffer.append(self._row_pending)
            self._row_pending = None

        return velocity_lin, velocity_yaw_rad_per_sec

    # ------------------------------------------------------------------------------------------------------------------
    # 3D Position Queue Interface (Native controller support)
    # ------------------------------------------------------------------------------------------------------------------
    def quaternion_to_euler(self, q):
        x, y, z, w = q
        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        t2 = +2.0 * (w * y - z * x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        return numpy.array([math.atan2(t0, t1), math.asin(t2), math.atan2(t3, t4)])

    def process_queue(self, xyz_fact, xyz_plan, qdr_fact, qdr_plan, queue_positions, queue_positions_xyz):
        if len(queue_positions) == 0:
            return numpy.zeros(3), numpy.zeros(3)
        delta_dist = numpy.linalg.norm(xyz_fact - xyz_plan)
        if delta_dist < self.tol_hit_dist_meters:
            queue_positions.pop(0)

        xyz_error = numpy.array(xyz_plan - xyz_fact)
        angular_error = (self.quaternion_to_euler(qdr_plan) - self.quaternion_to_euler(qdr_fact))
        angular_error = (angular_error + numpy.pi) % (2 * numpy.pi) - numpy.pi

        v_max = getattr(self.config, 'v_max', 25.0)
        vxyz_plan = numpy.clip(xyz_error * 1.5, -v_max, v_max)
        axyz_plan = numpy.clip(angular_error * 2.0, -1.0, 1.0)
        return vxyz_plan, axyz_plan
