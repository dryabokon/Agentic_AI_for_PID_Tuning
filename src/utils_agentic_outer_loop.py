import os
import re
import json
import numpy as np
from typing import Dict, Any, Tuple, List, Optional
import utils_experiment_analysis

# ----------------------------------------------------------------------------------------------------------------------
# Parameter Safety Bounds
# ----------------------------------------------------------------------------------------------------------------------
GAIN_BOUNDS = {
    'PID_kp_hor': (0.10, 2.50),
    'PID_kd_hor': (0.00, 0.50),
    'PID_kp_ver': (0.10, 2.50),
    'PID_kd_ver': (0.00, 0.50),
    'PID_kp_fwd': (0.10, 2.50),
    'PID_kd_fwd': (0.00, 0.50),
    'alpha_filter': (0.02, 0.30),
    'alpha_filter_fwd': (0.02, 0.30),
}


class OuterLoopAgenticTuner:
    """
    Outer-Loop Cognitive AI Agent for post-flight PID baseline gain optimization.
    Analyzes aggregated experiment telemetry metrics and updates baseline PID configuration.
    """

    def __init__(self, folder_runs: str = '../shared_runs/', config_path: str = './configs/PID_params_follow_me.py'):
        self.folder_runs = folder_runs
        self.config_path = config_path
        self.analyzer = utils_experiment_analysis.ExperimentAnalyzer(folder_runs)

    def load_current_params(self) -> Dict[str, float]:
        """Reads current baseline parameters from configuration file."""
        params = {}
        if not os.path.exists(self.config_path):
            alt_path = os.path.join('src', 'configs', 'PID_params_follow_me.py')
            if os.path.exists(alt_path):
                self.config_path = alt_path

        with open(self.config_path, 'r', encoding='utf-8') as f:
            content = f.read()

        for key in GAIN_BOUNDS.keys():
            match = re.search(rf'^\s*{key}\s*=\s*([0-9\.]+)', content, re.MULTILINE)
            if match:
                params[key] = float(match.group(1))
        return params

    def update_config_file(self, new_params: Dict[str, float]) -> None:
        """Safely rewrites parameter values in the python configuration file."""
        with open(self.config_path, 'r', encoding='utf-8') as f:
            content = f.read()

        for key, value in new_params.items():
            pattern = rf'^(\s*{key}\s*=\s*)([0-9\.]+)(.*)$'
            replacement = rf'\g<1>{value:.3f}\g<3>'
            content = re.sub(pattern, replacement, content, flags=re.MULTILINE)

        with open(self.config_path, 'w', encoding='utf-8') as f:
            f.write(content)

    def evaluate_run(self, run_folder: Optional[str] = None) -> Tuple[Dict[str, Any], List[str], Dict[str, float]]:
        """
        Analyzes flight diagnostics and recommends parameter updates.
        Returns (summary, reasoning_log, updated_params).
        """
        summary = self.analyzer.summarize(run_folder)
        diagnostics = self.analyzer.diagnose(run_folder)
        current_params = self.load_current_params()
        updated_params = dict(current_params)
        reasoning = []

        if 'error' in summary:
            reasoning.append(f"[WARN] Cannot evaluate run: {summary['error']}")
            return summary, reasoning, updated_params

        exp_id = summary.get('experiment') or summary.get('exp_id', 'UNKNOWN')
        reasoning.append(f"=== Outer-Loop Agentic Diagnostics for Experiment {exp_id} ===")

        # Diagnostic Extractors
        errs = summary.get('errors', {})
        hor_mean = errs.get('hor', {}).get('mean', 0.0)
        ver_mean = errs.get('ver', {}).get('mean', 0.0)
        fwd_mean = errs.get('fwd', {}).get('mean', 0.0)

        vel = summary.get('velocity', {})
        z_ratio = vel.get('z_vs_xy_ratio', 1.0)

        phases = summary.get('phases', {})
        far_pct = phases.get('far_pct', 0.0)

        fs = summary.get('final_state', {})
        state_hor = fs.get('state_hor', 'ok')
        state_ver = fs.get('state_ver', 'ok')
        state_fwd = fs.get('state_fwd', 'ok')
        misaligned = fs.get('centering_misaligned', False)

        laps = summary.get('laps', {})
        held_summary = laps.get('held_summary', '0/0')
        too_close = laps.get('frames_too_close', 0) or 0

        if laps.get('earlier_rule'):
            reasoning.append(f"  * Recorded before the follow distance (laps by the earlier rule, removed since): {held_summary}")
        else:
            reasoning.append(f"  * Laps held at the follow distance ({laps.get('follow_distance_m', 30.0):g} m): {held_summary}")
        reasoning.append(f"  * Frames nearer than the minimum distance ({laps.get('min_distance_m', 15.0):g} m): {too_close}")
        reasoning.append(f"  * Tracking Errors (mean): hor={hor_mean:.3f}, ver={ver_mean:.3f}, fwd={fwd_mean:.3f}")
        reasoning.append(f"  * Velocity Z/XY Ratio: {z_ratio:.2f}x | Far Zone: {far_pct:.1f}%")
        reasoning.append(f"  * Final Axis States: hor={state_hor}, ver={state_ver}, fwd={state_fwd} | Centering Misaligned={misaligned}")

        # --------------------------------------------------------------------------------------------------------------
        # COGNITIVE REASONING & PARAMETER TUNING RULES
        # --------------------------------------------------------------------------------------------------------------

        # Rule 1: Vertical Oscillation & Altitude Dominance (Z vs. XY)
        if z_ratio > 1.5 or ver_mean > 0.12 or state_ver == 'need_prevent_escape':
            old_kp = current_params.get('PID_kp_ver', 1.35)
            old_kd = current_params.get('PID_kd_ver', 0.15)
            # Damping enhancement: slightly lower Kp_ver or raise Kd_ver
            new_kd = min(GAIN_BOUNDS['PID_kd_ver'][1], old_kd + 0.02)
            new_kp = max(GAIN_BOUNDS['PID_kp_ver'][0], old_kp - 0.05) if z_ratio > 2.5 else old_kp
            updated_params['PID_kd_ver'] = new_kd
            updated_params['PID_kp_ver'] = new_kp
            reasoning.append(f"  [ACTION] Vertical damping adjustment: PID_kp_ver {old_kp:.2f}->{new_kp:.2f}, PID_kd_ver {old_kd:.2f}->{new_kd:.2f} (suppress altitude hunt, Z/XY={z_ratio:.1f}x)")

        # Rule 2: Horizontal Heading Oscillations
        if state_hor == 'need_damping' or hor_mean > 0.08:
            old_kp = current_params.get('PID_kp_hor', 1.10)
            old_kd = current_params.get('PID_kd_hor', 0.05)
            new_kp = max(GAIN_BOUNDS['PID_kp_hor'][0], old_kp - 0.05)
            new_kd = min(GAIN_BOUNDS['PID_kd_hor'][1], old_kd + 0.01)
            updated_params['PID_kp_hor'] = new_kp
            updated_params['PID_kd_hor'] = new_kd
            reasoning.append(f"  [ACTION] Horizontal heading damping: PID_kp_hor {old_kp:.2f}->{new_kp:.2f}, PID_kd_hor {old_kd:.2f}->{new_kd:.2f}")

        # Rule 3: The Distance Axis. The drone came nearer than the minimum: soften the gain and damp it, before
        # anything else. Else, if it stays beyond the follow band or is slow to reach the follow distance: more gain.
        if too_close > 0:
            old_kp = current_params.get('PID_kp_fwd', 1.10)
            old_kd = current_params.get('PID_kd_fwd', 0.05)
            new_kp = max(GAIN_BOUNDS['PID_kp_fwd'][0], old_kp - 0.10)
            new_kd = min(GAIN_BOUNDS['PID_kd_fwd'][1], old_kd + 0.02)
            updated_params['PID_kp_fwd'] = new_kp
            updated_params['PID_kd_fwd'] = new_kd
            reasoning.append(f"  [ACTION] Softened the distance axis: PID_kp_fwd {old_kp:.2f}->{new_kp:.2f}, PID_kd_fwd {old_kd:.2f}->{new_kd:.2f} (the drone came nearer than the minimum distance, {too_close} frames)")
        elif (far_pct > 50.0 or state_fwd == 'need_gain') and not misaligned:
            old_kp = current_params.get('PID_kp_fwd', 1.10)
            new_kp = min(GAIN_BOUNDS['PID_kp_fwd'][1], old_kp + 0.10)
            updated_params['PID_kp_fwd'] = new_kp
            reasoning.append(f"  [ACTION] Increased forward gain: PID_kp_fwd {old_kp:.2f}->{new_kp:.2f} (reach the follow distance sooner, far_pct={far_pct:.1f}%)")

        # Rule 4: Centering Misalignment Gating & Filtering
        if misaligned:
            old_alpha = current_params.get('alpha_filter_fwd', 0.05)
            new_alpha = min(GAIN_BOUNDS['alpha_filter_fwd'][1], old_alpha + 0.01)
            updated_params['alpha_filter_fwd'] = new_alpha
            reasoning.append(f"  [ACTION] Smoothed forward filter: alpha_filter_fwd {old_alpha:.2f}->{new_alpha:.2f} (mitigate centering misalignment)")

        # Log & Return
        return summary, reasoning, updated_params

    def run_agentic_optimization_step(self, run_folder: Optional[str] = None) -> Tuple[Dict[str, float], List[str]]:
        """Executes one outer-loop cognitive tuning step and saves updated configuration."""
        summary, reasoning, updated_params = self.evaluate_run(run_folder)
        exp_id = summary.get('exp_id', 'LATEST')

        print("\n".join(reasoning))

        self.update_config_file(updated_params)
        print(f"[AGENTIC OUTER-LOOP] Updated configuration written to {self.config_path}")

        # Save history entry
        history_file = os.path.join(self.folder_runs, 'agentic_tuning_history.json')
        history = []
        if os.path.exists(history_file):
            try:
                with open(history_file, 'r', encoding='utf-8') as f:
                    history = json.load(f)
            except Exception:
                history = []

        history.append({
            'exp_id': exp_id,
            'reasoning': reasoning,
            'updated_params': updated_params
        })

        with open(history_file, 'w', encoding='utf-8') as f:
            json.dump(history, f, indent=2)

        return updated_params, reasoning


if __name__ == '__main__':
    tuner = OuterLoopAgenticTuner()
    updated_params, reasoning = tuner.run_agentic_optimization_step()
