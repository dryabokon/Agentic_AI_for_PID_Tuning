from DL import config_base
# ----------------------------------------------------------------------------------------------------------------------
class pid_params(config_base.cnfg_base):
    folder_out = None
    alpha_filter     = 0.150  # fast, responsive hor/ver tracking
    alpha_filter_fwd = 0.220  # fast forward closing response

    # Scale-matched intercept detection thresholds for 10 m/s target pursuit
    th_intercept_started = 0.02
    th_intercept_complete = 0.10

    # Proportional Navigation (PN) Navigation Constant
    N_nav = 4.5

    # hor
    PID_tol_hor = 0.02
    PID_kp_hor = 1.200
    PID_kd_hor = 0.100
    PID_ki_hor = 0.0
    max_d_hor = 3.0

    # ver
    PID_tol_ver = 0.02
    PID_kp_ver = 1.200
    PID_kd_ver = 0.390
    PID_ki_ver = 0.0
    max_d_ver = 1.5

    # fwd — strong forward closing gain for 10 m/s pursuit
    PID_tol_fwd = 0.02
    PID_kp_fwd = 2.000
    PID_kd_fwd = 0.050
    PID_ki_fwd = 0.0
    max_d_fwd = 4.0

    cmd_hor_prev = 0.0
    cmd_ver_prev = 0.0
    cmd_fwd_prev = 0.0

    diag_filtered = 0.0
    error_ver_filtered = 0.0
    error_fwd_filtered = 0.0
    error_hor_filtered = 0.0
    error_fwd_prev = 0.0
    error_hor_prev = 0.0
    error_ver_prev = 0.0

    integral_hor = 0.0
    integral_ver = 0.0
    integral_fwd = 0.0

    integral_max_hor = 0.3
    integral_max_ver = 0.3
    integral_max_fwd = 0.15
    party = False
    # ----------------------------------------------------------------------------------------------------------------------
