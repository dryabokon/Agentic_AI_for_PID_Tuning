#!/bin/bash
command_line_args=$@
#----------------------------------------------------------------------------------------------------------------------
tmux_script="start_tmux_quad.sh"
#----------------------------------------------------------------------------------------------------------------------
cleanup() {
  docker stop "$docker_container_name" >/dev/null 2>&1; docker rm "$docker_container_name" >/dev/null 2>&1 || true
}
#----------------------------------------------------------------------------------------------------------------------
tmux kill-session -t mixed_session 2>/dev/null
#----------------------------------------------------------------------------------------------------------------------
tmux new-session -d -s mixed_session
tmux split-window -h -l 10
t_docker=0
t_main=1
docker_image_name="sitlserver"
docker_container_name="sitl_container"
PATH_VENV="/home/$USER/sources/venv/p310_ms_airsim"
#----------------------------------------------------------------------------------------------------------------------
docker stop $(docker ps -aq --filter ancestor=$docker_image_name) >/dev/null 2>&1
docker rm   $(docker ps -aq --filter ancestor=$docker_image_name) >/dev/null 2>&1 || true
#----------------------------------------------------------------------------------------------------------------------
docker stop $docker_container_name >/dev/null 2>&1; docker rm $docker_container_name >/dev/null 2>&1 || true
docker stop "firefly_container" >/dev/null 2>&1;   docker rm "firefly_container" >/dev/null 2>&1 || true
#----------------------------------------------------------------------------------------------------------------------
xhost +local:$(whoami) >/dev/null 2>&1
username=rosuser
#----------------------------------------------------------------------------------------------------------------------
tmux send-keys -t $t_docker "bash -i" Enter
tmux send-keys -t $t_docker "docker run -it --rm \
--name $docker_container_name  \
-p 5000:5000 \
--gpus all \
--env DEVICE_PATH=$DEVICE_PATH \
--volume $(pwd)/shared_runs:/home/$username/shared_runs \
--volume $(pwd)/src:/home/$username/src \
--volume $(pwd)/tools:/home/$username/tools \
--volume $(pwd)/infrastructure:/home/$username/infrastructure \
--workdir /home/$username \
${port:+$port} \
$docker_image_name \
bash -c \"/home/$username/infrastructure/$tmux_script $command_line_args\"" Enter
echo "Waiting until ROS2 wrapper is available on port 5000 ..."
until curl -s http://127.0.0.1:5000 >/dev/null 2>&1; do sleep 1; done
tmux send-keys -t $t_main   "bash -i" Enter
tmux send-keys -t $t_main   "source \"$PATH_VENV/bin/activate\" && clear" Enter
#tmux send-keys -t $t_main   "bash -c \"cd '$(pwd)/src'\"" Enter
tmux send-keys -t $t_main   "bash -c \"cd '$(pwd)/src' && python3 ./main_experiment.py $command_line_args\"" Enter
#----------------------------------------------------------------------------------------------------------------------
tmux select-pane -t $t_main
trap cleanup EXIT INT TERM
echo "Experiment started in tmux session 'mixed_session'."
echo "Waiting for main_experiment.py to start..."
for i in {1..30}; do
    if pgrep -f main_experiment.py >/dev/null; then
        break
    fi
    sleep 0.5
done

if pgrep -f main_experiment.py >/dev/null; then
    echo "main_experiment.py is running. Monitoring progress..."
    while pgrep -f main_experiment.py >/dev/null; do
        sleep 2
    done
    echo "main_experiment.py has finished."
    echo "Generating experiment analysis and scientific plots..."
    (cd src && "$PATH_VENV/bin/python3" utils_experiment_analysis.py ../shared_runs --run_id LATEST --scientific)
else
    echo "Error: main_experiment.py did not start."
fi
#----------------------------------------------------------------------------------------------------------------------
echo "Check result in $(ls -td ./shared_runs/*/ | head -n 1)"