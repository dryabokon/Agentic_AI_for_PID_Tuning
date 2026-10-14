from DL import config_base
# ----------------------------------------------------------------------------------------------------------------------
class pid_params(config_base.cnfg_base):
    folder_out = None
    alpha_filter     = 0.10  # smooth hor/ver tracking
    alpha_filter_fwd = 0.10  # smooth fwd, avoid overshooting close target

    th_intercept_started = 0.05
    th_intercept_complete = 0.25

    # hor
    PID_tol_hor = 0.05
    PID_kp_hor = 1.00
    PID_kd_hor = 0.0
    PID_ki_hor = 0.0
    max_d_hor = 2.0

    # ver
    PID_tol_ver = 0.05
    PID_kp_ver = 1.20
    PID_kd_ver = 0.40
    PID_ki_ver = 0.0
    max_d_ver = 1.0

    # fwd — loose tol, some kd to prevent crash into close target
    PID_tol_fwd = 0.05
    PID_kp_fwd = 0.75
    PID_kd_fwd = 0.05
    PID_ki_fwd = 0.0
    max_d_fwd = 3.0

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
