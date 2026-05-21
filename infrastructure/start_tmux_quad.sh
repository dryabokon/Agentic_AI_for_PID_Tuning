#!/bin/bash
#----------------------------------------------------------------------------------------------------------------------
username=rosuser
command_line_args=$@
#----------------------------------------------------------------------------------------------------------------------
DEVICE_PATH=${DEVICE_PATH}
#----------------------------------------------------------------------------------------------------------------------
fcu_url="udp://:14540@"
#----------------------------------------------------------------------------------------------------------------------
source /opt/ros/humble/setup.bash
#----------------------------------------------------------------------------------------------------------------------
tmux new-session -d -s split_session
tmux split-window -v
tmux select-pane -t 1
tmux split-window -h
tmux select-pane -t 0
tmux split-window -h
tmux select-pane -t 3
tmux split-window -h
tmux select-pane -t 1
tmux split-window -h
tmux select-pane -t 0
tmux split-window -h
tmux select-pane -t 4
tmux split-window -h
#----------------------------------------------------------------------------------------------------------------------
# 0123
# 4567
#----------------------------------------------------------------------------------------------------------------------
t_mavproxy=0
t_node_PID=1
t_state=2
t_pose=3
t_ros=4
t_flask=5
#----------------------------------------------------------------------------------------------------------------------
config_target="px4_sitl_default"
#----------------------------------------------------------------------------------------------------------------------
exp_id=$(printf "%03d" $(( $(basename $(ls -td ./shared_runs/*/ | head -n1 | sed 's:/*$::')) + 1 )))
folder_out="/home/$username/shared_runs/$exp_id/"
#----------------------------------------------------------------------------------------------------------------------
tmux send-keys -t $t_mavproxy "bash" Enter
tmux send-keys -t $t_mavproxy "cd /home/$username/PX4-Autopilot" Enter
tmux send-keys -t $t_mavproxy "make $config_target sihsim_quadx" Enter
sleep 4
#----------------------------------------------------------------------------------------------------------------------
tmux send-keys -t $t_mavproxy "param set SYS_HAS_GPS 1" Enter
# --- Motion smoothness ---
tmux send-keys -t $t_mavproxy "param set MPC_ACC_DOWN_MAX 15.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_ACC_UP_MAX 15.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_ACC_HOR 15.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_ACC_HOR_MAX 15.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_JERK_AUTO 80.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_JERK_MAX 500.0" Enter

# --- Vertical speeds ---
tmux send-keys -t $t_mavproxy "param set MPC_LAND_SPEED 20.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_TKO_SPEED 20.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_Z_V_AUTO_DN 20.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_Z_V_AUTO_UP 20.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_Z_VEL_MAX_DN 20.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_Z_VEL_MAX_UP 20.0" Enter
tmux send-keys -t $t_mavproxy "param set LNDMC_Z_VEL_MAX 2.0" Enter

# --- Horizontal speeds ---
tmux send-keys -t $t_mavproxy "param set MPC_XY_CRUISE 30.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_XY_VEL_MAX 30.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_VEL_MANUAL 28.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_XY_VEL_ALL 30.0" Enter

# --- Yaw control (smooth rotation) ---
tmux send-keys -t $t_mavproxy "param set MPC_YAWRAUTO_MAX 30.0" Enter
tmux send-keys -t $t_mavproxy "param set MC_YAWRATE_MAX 45.0" Enter

# --- Tilt limits (cinematic = less tilt) ---
tmux send-keys -t $t_mavproxy "param set MIS_TAKEOFF_ALT 10.0" Enter
tmux send-keys -t $t_mavproxy "param set MPC_TILTMAX_AIR 90" Enter
tmux send-keys -t $t_mavproxy "param set MPC_MAN_TILT_MAX 90" Enter
tmux send-keys -t $t_mavproxy "param set FD_FAIL_P 100" Enter
tmux send-keys -t $t_mavproxy "param set MPC_TILTMAX_LND 10" Enter

# --- Acro limits ---
tmux send-keys -t $t_mavproxy "param set MC_ACRO_P_MAX 120.0" Enter
tmux send-keys -t $t_mavproxy "param set MC_ACRO_R_MAX 120.0" Enter
tmux send-keys -t $t_mavproxy "param set MC_ACRO_Y_MAX 80.0" Enter
tmux send-keys -t $t_mavproxy "param set MC_PITCHRATE_MAX 1800.0" Enter
tmux send-keys -t $t_mavproxy "param set MC_ROLLRATE_MAX 1800.0" Enter
tmux send-keys -t $t_mavproxy "param set MC_AIRMODE 1" Enter
tmux send-keys -t $t_mavproxy "param set MPC_MANTHR_MIN 0" Enter
tmux send-keys -t $t_mavproxy "param set MC_ACRO_SUPEXPO 0.95" Enter
tmux send-keys -t $t_mavproxy "param set MC_ACRO_SUPEXPOY 0.7" Enter

# --- Safety ---
tmux send-keys -t $t_mavproxy "param set COM_DISARM_LAND -1" Enter
tmux send-keys -t $t_mavproxy "param set COM_DISARM_PRFLT 0" Enter
tmux send-keys -t $t_mavproxy "param set COM_ARM_WO_GPS 1" Enter
tmux send-keys -t $t_mavproxy "param set NAV_RCL_ACT 0" Enter
tmux send-keys -t $t_mavproxy "param set NAV_DLL_ACT 0" Enter
tmux send-keys -t $t_mavproxy "param set COM_RC_LOSS_T 60" Enter

# --- Land detector ---
tmux send-keys -t $t_mavproxy "param set LNDMC_XY_VEL_MAX 1.5" Enter
tmux send-keys -t $t_mavproxy "param set LNDMC_ROT_MAX 20.0" Enter
tmux send-keys -t $t_mavproxy "param set LNDMC_TRIG_TIME 1.0" Enter

# --- Simulation ---
tmux send-keys -t $t_mavproxy "param set SIH_T_MAX 8.0" Enter
tmux send-keys -t $t_mavproxy "param set SIH_MASS 1.0" Enter

tmux send-keys -t $t_mavproxy "param save" Enter
#----------------------------------------------------------------------------------------------------------------------
tmux send-keys -t $t_ros "bash" Enter
tmux send-keys -t $t_ros "ros2 launch mavros px4.launch fcu_url:=$fcu_url" Enter
#----------------------------------------------------------------------------------------------------------------------
tmux send-keys -t $t_flask "cd src && python3 node_flask_wrapper.py" Enter
sleep 4
tmux send-keys -t $t_node_PID "cd src && python3 ./node_PID.py --folder_out $folder_out $command_line_args" Enter
tmux send-keys -t $t_state   "ros2 topic echo /mavros/state" Enter
tmux send-keys -t $t_pose    "ros2 topic echo /mavros/local_position/pose" Enter
tmux select-pane -t $t_pose
tmux attach -t split_session