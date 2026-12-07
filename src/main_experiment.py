import sys
import warnings
warnings.filterwarnings("ignore")
# ----------------------------------------------------------------------------------------------------------------------
sys.path.append('../tools')
import tools_IO
# ----------------------------------------------------------------------------------------------------------------------
from configs import config_air as mission_config
from configs import PID_params_follow_me
import utils_experiment_ops
import utils_experiment_analysis
# ----------------------------------------------------------------------------------------------------------------------
folder_runs = '../shared_runs/'
# ----------------------------------------------------------------------------------------------------------------------
config = mission_config.cnfg_experiment()
A = utils_experiment_analysis.ExperimentAnalyzer(folder_runs)
# ----------------------------------------------------------------------------------------------------------------------
exp_id = tools_IO.get_sub_folder_from_folder(folder_runs)[-1]
# ----------------------------------------------------------------------------------------------------------------------
if __name__ == '__main__':

    sys.argv = sys.argv[:1]               # the arguments were the experiment's config (above); the PID's parser knows none of them
    E = utils_experiment_ops.Experimentor(folder_runs, config, PID_params_follow_me.pid_params())
    if config.mission == 'console':       # --mission console: the operator console leads the flight (page: /console)
        E.MissionManager.run_mission_console()
    else:
        E.MissionManager.run_mission_follow_me(n_teleport_cycles=10)
    E.close_experiment()
    E.construct_report()




