import sys
import os
import argparse
import importlib
import warnings
warnings.filterwarnings("ignore")

sys.path.append('../tools')
import tools_IO
from configs import config_air as mission_config
from configs import PID_params_follow_me
import utils_experiment_ops
import utils_experiment_analysis
import utils_agentic_outer_loop

def run_agentic_campaign(num_runs: int = 3, n_teleport_cycles: int = 5):
    folder_runs = '../shared_runs/'
    print(f"================================================================")
    print(f"   STARTING DUAL-LOOP AGENTIC PID TUNING CAMPAIGN ({num_runs} RUNS)")
    print(f"================================================================")

    tuner = utils_agentic_outer_loop.OuterLoopAgenticTuner(folder_runs)

    for i in range(1, num_runs + 1):
        print(f"\n>>> ITERATION {i}/{num_runs}: Executing Pursuit Mission...")

        # Reload PID params config module to ensure latest gains are active
        importlib.reload(PID_params_follow_me)
        pid_cfg = PID_params_follow_me.pid_params()

        print(f"    Initial Gains -> kp_hor: {pid_cfg.PID_kp_hor:.2f}, kp_ver: {pid_cfg.PID_kp_ver:.2f}, kp_fwd: {pid_cfg.PID_kp_fwd:.2f}")

        config = mission_config.cnfg_experiment()
        E = utils_experiment_ops.Experimentor(folder_runs, config, pid_cfg)
        run_folder = E.folder_output_current_experiment

        E.MissionManager.run_mission_follow_me(n_teleport_cycles=n_teleport_cycles)
        E.close_experiment()
        E.construct_report()

        print(f"    Mission Completed. Output directory: {run_folder}")

        # Step 1: Scientific Diagnostics & Plot Generation
        print(f"    Generating scientific metrics and plots...")
        analyzer = utils_experiment_analysis.ExperimentAnalyzer(folder_runs)
        try:
            analyzer.plot_scientific(run_folder)
        except Exception as err:
            print(f"    [WARN] Plot generation notice: {err}")

        # Step 2: Outer-Loop Agentic Tuning & Baseline Update
        print(f"    Executing Outer-Loop Agentic Evaluation & Gain Update...")
        updated_params, reasoning = tuner.run_agentic_optimization_step(run_folder)

    # Post-Campaign Outer-Loop Convergence Analysis
    print(f"\n================================================================")
    print(f"   CAMPAIGN COMPLETE. Generating Convergence Diagnostics...")
    print(f"================================================================")
    try:
        analyzer = utils_experiment_analysis.ExperimentAnalyzer(folder_runs)
        analyzer.plot_outer_loop_convergence()
        print(f"    Convergence plot saved successfully.")
    except Exception as err:
        print(f"    Notice on convergence plot generation: {err}")

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Agentic AI PID Tuning Campaign')
    parser.add_argument('--num_runs', type=int, default=3, help='Number of iterative runs')
    parser.add_argument('--cycles', type=int, default=5, help='Target teleport cycles per run')
    args, unknown = parser.parse_known_args()
    sys.argv = [sys.argv[0]] + unknown

    run_agentic_campaign(num_runs=args.num_runs, n_teleport_cycles=args.cycles)
