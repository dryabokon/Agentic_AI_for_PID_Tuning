import numpy
import pandas
# ----------------------------------------------------------------------------------------------------------------------
_KP_LO, _KP_HI       =  0.10, 1.20
_KD_LO, _KD_HI       =  0.00, 0.50
_ALPHA_LO, _ALPHA_HI =  0.05, 0.30
_KP_UP,    _KP_DOWN   = +0.05, -0.10
_KP_ESCAPE            = +0.08  # need_prevent_escape step — was *3 (0.15), reduced to prevent overshoot
_KD_UP,    _KD_DOWN   = +0.02, -0.01
_ALPHA_UP, _ALPHA_DOWN = +0.02, -0.02

_AXES = [
    ('hor', 'PID_kp_hor', 'PID_kd_hor', False),
    ('ver', 'PID_kp_ver', 'PID_kd_ver', True),
    ('fwd', 'PID_kp_fwd', 'PID_kd_fwd', True),
]
# ----------------------------------------------------------------------------------------------------------------------
class PID_Tuner:

    def __init__(self, pid_params):
        self.req_id     = 0      # owned by MissionPlanner._refresh_and_tune
        self.pid_params = pid_params
        return

    # ------------------------------------------------------------------------------------------------------------------
    def _read(self, row, col):
        v = row.get(col, numpy.nan)
        return float(v) if pandas.notna(v) else float('nan')

    # ------------------------------------------------------------------------------------------------------------------
    def _apply(self, attr, delta, lo, hi, changes):
        old = float(getattr(self.pid_params, attr))
        new = float(numpy.clip(old + delta, lo, hi))
        if abs(new - old) > 1e-6:
            setattr(self.pid_params, attr, new)
            changes.append((attr, old, new))

    # ------------------------------------------------------------------------------------------------------------------
    def do_tune(self, df_log_reach):
        if df_log_reach is None or df_log_reach.empty:
            return [], {}

        row                  = df_log_reach.iloc[-1]
        centering_misaligned = bool(row.get('centering_misaligned', False))
        changes, states      = [], {}

        for suffix, kp_attr, kd_attr, tune_kd in _AXES:
            state   = str(row.get('state_' + suffix, 'ok'))
            states[suffix] = state
            fwd_err = self._read(row, 'error_fwd') if suffix == 'fwd' else 0.0

            if state == 'need_prevent_escape':
                self._apply(kp_attr, _KP_ESCAPE, _KP_LO, _KP_HI, changes)

            elif state == 'need_damping':
                self._apply(kp_attr, _KP_DOWN, _KP_LO, _KP_HI, changes)
                if tune_kd and float(getattr(self.pid_params, kp_attr)) > _KP_LO + 1e-6:
                    self._apply(kd_attr, _KD_UP, _KD_LO, _KD_HI, changes)

            elif state == 'need_gain':
                far_target = fwd_err > 0.50
                if far_target:
                    self._apply(kp_attr, _KP_UP, _KP_LO, _KP_HI, changes)
                elif centering_misaligned and suffix == 'fwd' and fwd_err > 0.30:  # relaxed: only block when very off-axis
                    self._apply(kp_attr, _KP_DOWN, _KP_LO, _KP_HI, changes)
                else:
                    self._apply(kp_attr, _KP_UP, _KP_LO, _KP_HI, changes)         # no CVE-decline back-off
                    if tune_kd and self._read(row, 'cmd_sat_' + suffix) < 0.1:
                        self._apply(kd_attr, _KD_DOWN, _KD_LO, _KD_HI, changes)

            elif state == 'ok':
                kp_step = _KP_UP * 2 if suffix == 'fwd' else _KP_UP               # push fwd harder when already ok
                if not (centering_misaligned and suffix == 'fwd' and fwd_err > 0.30):
                    self._apply(kp_attr, kp_step, _KP_LO, _KP_HI, changes)

        kd_hor_at_ceil   = float(getattr(self.pid_params, 'PID_kd_hor')) >= _KD_HI - _KD_UP
        kd_ver_at_ceil   = float(getattr(self.pid_params, 'PID_kd_ver')) >= _KD_HI - _KD_UP
        damping_stuck_hv = (states.get('hor') == 'need_damping' and kd_hor_at_ceil) or \
                           (states.get('ver') == 'need_damping' and kd_ver_at_ceil)
        sluggish_hv      = (states.get('hor') in ('need_gain', 'need_prevent_escape') and self._read(row, 'cmd_sat_hor') < 0.1) or \
                           (states.get('ver') in ('need_gain', 'need_prevent_escape') and self._read(row, 'cmd_sat_ver') < 0.1)
        if damping_stuck_hv:
            self._apply('alpha_filter', _ALPHA_DOWN, _ALPHA_LO, _ALPHA_HI, changes)
        elif sluggish_hv:
            self._apply('alpha_filter', _ALPHA_UP,   _ALPHA_LO, _ALPHA_HI, changes)

        kd_fwd_at_ceil = float(getattr(self.pid_params, 'PID_kd_fwd')) >= _KD_HI - _KD_UP
        fwd_err        = self._read(row, 'error_fwd')
        cmd_sat_fwd    = self._read(row, 'cmd_sat_fwd')
        if states.get('fwd') == 'need_damping' and kd_fwd_at_ceil:
            self._apply('alpha_filter_fwd', _ALPHA_DOWN, _ALPHA_LO, _ALPHA_HI, changes)
        elif states.get('fwd') == 'need_gain' and cmd_sat_fwd < 0.1:               # no cve_declining requirement
            self._apply('alpha_filter_fwd', _ALPHA_UP,   _ALPHA_LO, _ALPHA_HI, changes)

        return changes, states
    # ------------------------------------------------------------------------------------------------------------------