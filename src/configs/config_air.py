import numpy
from DL import config_base
# ----------------------------------------------------------------------------------------------------------------------
class cnfg_experiment(config_base.cnfg_base):
    folder_out = None
    connection_flight_controller = 'http://127.0.0.1:5000'    # the PX4 wrapper; 'none': the native controller
    ui_port = 8509                       # the experiment's page; the console's own server (console_demo.py) gives its sessions another
    # ==================================================================================================================
    # SCENE
    UE = '4'
    SITL_obj_filename = '../scenes/s07_ground_leaflet/scene.obj'
    #SITL_empty_scene = '../scenes/s08_ground_leaflet_empty/scene.obj'
    SITL_W,SITL_H = 640,480
    SITL_home_X,SITL_home_Y,SITL_home_Z = -0.0, +0.0, +0.0
    cam_pitch_deg = 0  # (-)ground (+)sky
    fov_deg = 50
    height_abs_BEV = 500
    # ==================================================================================================================
    # TARGET
    v_max_target = 3.0
    SITL_target_object_name = 'quad'
    SITL_target_X, SITL_target_Y, SITL_target_Z = +100.0, +120.0, 12.0
    circuit_target = 'clover'
    # ==================================================================================================================
    # PERCEPTION
    do_detection = False                 #switch between real detector and SITL mocked detector
    n_frames_target_ready = 6
    # ==================================================================================================================
    # PATH PLANNING
    PID_name = 'follow'
    v_max = v_max_target * 2.5
    v_rpm_max = 6.0
    tol_reach_dist_meters = 3.0          # a waypoint counts as reached within this
    elevation_above_target = 6
    distance_xy_target = 50
    tuner_period = 100
    tuner_on = False                     # the in-flight tuner of the follow's gains (utils_PID_tuner_deterministic): off,
                                         # so the gains stay what the baseline or the console's set_follow made them
    # ==================================================================================================================
    # FOLLOWING AT A DISTANCE: the drone keeps the target in the frame from follow_distance_m and backs away when it is
    # nearer. Nearer than follow_min_distance_m fails the lap. A lap counts when the target is kept between the minimum
    # and follow_max_distance_m for follow_hold_s without a break.
    follow_distance_m = 30.0
    follow_min_distance_m = 15.0
    follow_max_distance_m = 60.0
    follow_hold_s = 30.0
    target_diag_px_m = 900.0             # the target's diagonal in the frame (px) x its distance (m): runs 107, 108, 113
    # ==================================================================================================================
    # MISSIONS
    mission = 'follow_me'              # manual | follow_me | circuit | console (commanded live: /console)
    mission_max_duration = 180
    do_party = True                      # a lap ends when the target has been held at the follow distance
    circuit = None
    # ==================================================================================================================
    # VISUALIZATION and REPORTING
    BEV_mode = 'dynamic'
    do_save_video = True


















