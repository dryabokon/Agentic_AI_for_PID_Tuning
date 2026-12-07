import os
import re
import sys
import glob
import argparse
import numpy as np
import pandas as pd
from typing import Optional

# Set up matplotlib backend for headless operation before importing pyplot
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# --- domain constants (mirrors source code) ---
_HOR_EDGE_TH          = 0.25   # utils_PID_05_follow.py
_VER_EDGE_TH          = 0.25
_CENTERING_MISALIGN   = 0.15   # utils_PID_reporting.py
_TUNER_INTERVAL       = 100    # frames between tuner calls
# following at a distance: the defaults of configs/config_air.py, for runs whose saved config has no such keys
_FOLLOW_DEFAULTS      = {'follow_distance_m': 30.0, 'follow_min_distance_m': 15.0, 'follow_max_distance_m': 60.0,
                         'target_diag_px_m': 900.0}

_CONFIG_KEYS = [
    'v_max', 'v_max_target', 'circuit_target', 'mission',
    'follow_distance_m', 'follow_min_distance_m', 'follow_max_distance_m', 'follow_hold_s', 'target_diag_px_m',
    'tol_reach_dist_meters', 'cam_pitch_deg',
]
_PID_KEYS = [
    'PID_kp_fwd', 'PID_kp_hor', 'PID_kp_ver',
    'PID_kd_fwd', 'PID_kd_hor', 'PID_kd_ver',
    'alpha_filter', 'alpha_filter_fwd',
]

def count_peaks(series):
    vals = series.dropna().values
    peaks = 0
    for i in range(1, len(vals)-1):
        if (vals[i] > vals[i-1] and vals[i] > vals[i+1]) or \
           (vals[i] < vals[i-1] and vals[i] < vals[i+1]):
            peaks += 1
    return peaks

def resolve_runs_dir(specified_dir: str) -> str:
    if os.path.exists(specified_dir):
        return os.path.normpath(specified_dir)
    # Check parent sibling (e.g. if run from src/)
    parent_sibling = os.path.join("..", specified_dir)
    if os.path.exists(parent_sibling):
        return os.path.normpath(parent_sibling)
    return os.path.normpath(specified_dir)

# ----------------------------------------------------------------------------------------------------------------------
class ExperimentAnalyzer:

    def __init__(self, folder_runs: str):
        self.folder_runs = os.path.normpath(folder_runs)

    # ------------------------------------------------------------------------------------------------------------------
    @property
    def latest_folder(self) -> str:
        entries = [
            e for e in os.listdir(self.folder_runs)
            if os.path.isdir(os.path.join(self.folder_runs, e))
        ]
        if not entries:
            raise FileNotFoundError(f'No subfolders in {self.folder_runs}')
        
        # Sort numerically if names are digits, otherwise lexicographically
        def sort_key(name):
            if name.isdigit():
                return (0, int(name))
            return (1, name)
            
        entries.sort(key=sort_key)
        return os.path.join(self.folder_runs, entries[-1])

    def _resolve(self, folder: Optional[str]) -> str:
        if folder is None or (isinstance(folder, str) and folder.upper() == 'LATEST'):
            return self.latest_folder
        path = os.path.normpath(folder)
        if os.path.exists(path):
            return path
        joined = os.path.join(self.folder_runs, folder)
        if os.path.exists(joined):
            return os.path.normpath(joined)
        return path

    # ------------------------------------------------------------------------------------------------------------------
    @staticmethod
    def _parse_config(folder: str) -> dict:
        path = os.path.join(folder, 'df_config.csv')
        result = {}
        if not os.path.isfile(path):
            return result
        with open(path) as f:
            for line in f:
                m = re.match(r'\|\s*\d+\s*\|\s*(\w+)\s*\|\s*(.*?)\s*\|', line)
                if m:
                    result[m.group(1)] = m.group(2).strip()
        return result

    @staticmethod
    def _parse_pid_params(folder: str) -> dict:
        path = os.path.join(folder, 'PID_params.py')
        result = {}
        if not os.path.isfile(path):
            return result
        with open(path) as f:
            for line in f:
                m = re.match(r'\s+(\w+)\s*=\s*(.+)', line)
                if m:
                    k, v = m.group(1).strip(), m.group(2).strip()
                    try:
                        result[k] = float(v)
                    except ValueError:
                        result[k] = v
        return result

    @staticmethod
    def _load_pid_ext(folder: str) -> Optional[pd.DataFrame]:
        path = os.path.join(folder, 'df_PID_ext.csv')
        if not os.path.isfile(path):
            return None
        df = pd.read_csv(path)
        return df if not df.empty else None

    @staticmethod
    def _load_pid_int(folder: str) -> Optional[pd.DataFrame]:
        path = os.path.join(folder, 'df_PID_int.csv')
        if not os.path.isfile(path):
            return None
        df = pd.read_csv(path)
        return df if not df.empty else None

    @staticmethod
    def _load_track2(folder: str) -> Optional[pd.DataFrame]:
        path = os.path.join(folder, 'df_track2.csv')
        if not os.path.isfile(path):
            return None
        df = pd.read_csv(path)
        return df if not df.empty else None

    @staticmethod
    def _load_metrics(folder: str) -> Optional[pd.DataFrame]:
        path = os.path.join(folder, 'df_PID_metrics.csv')
        if not os.path.isfile(path):
            return None
        df = pd.read_csv(path)
        return df if not df.empty else None

    # ------------------------------------------------------------------------------------------------------------------
    def summarize(self, folder: Optional[str] = None) -> dict:
        folder = self._resolve(folder)
        exp_id = os.path.basename(folder)

        cfg     = self._parse_config(folder)
        pid     = self._parse_pid_params(folder)
        df      = self._load_pid_ext(folder)
        metrics = self._load_metrics(folder)

        s = {'experiment': exp_id, 'folder': folder}
        s['config']    = {k: cfg.get(k) for k in _CONFIG_KEYS}
        s['pid_final'] = {k: pid.get(k) for k in _PID_KEYS}

        if df is None:
            s['error'] = 'df_PID_ext.csv missing or empty'
            return s

        n = len(df)
        s['duration_frames'] = n
        s['duration_sec']    = round(float(df['dt_raw'].sum()), 1)
        s['time_start']      = df['time'].iloc[0]
        s['time_end']        = df['time'].iloc[-1]

        diag = df['diag_filtered']
        dist = df['target_distance_m'] if 'target_distance_m' in df.columns else pd.Series([float('nan')] * n)
        follow = {k: float(cfg.get(k) if isinstance(cfg.get(k), (int, float)) else v) for k, v in _FOLLOW_DEFAULTS.items()}
        d_min, d_max = follow['follow_min_distance_m'], follow['follow_max_distance_m']
        # metres to the target: the simulator's own where the run logged it, else read off the target's size
        dist_any = dist.where(dist.notna(), follow['target_diag_px_m'] / diag.where(diag > 0))

        s['distance'] = {
            'dist_start_m':  round(float(dist.iloc[0]),  1),
            'dist_end_m':    round(float(dist.iloc[-1]), 1),
            'dist_min_m':    round(float(dist.min()),    1),
            'diag_start_px': round(float(diag.iloc[0]),  1),
            'diag_end_px':   round(float(diag.iloc[-1]), 1),
            'diag_max_px':   round(float(diag.max()),    1),
        }

        dt_arr = df['dt_raw'].values
        d_diag = np.diff(diag.values) / np.maximum(dt_arr[1:], 1e-3)
        d_diag_tail = d_diag[-50:] if len(d_diag) >= 50 else d_diag
        def _safe_nanmean(a): return round(float(np.nanmean(a)), 1) if len(a) > 0 and not np.all(np.isnan(a)) else float('nan')
        s['size_rate'] = {
            'mean_px_per_sec':   _safe_nanmean(d_diag),
            'last50_px_per_sec': _safe_nanmean(d_diag_tail),
        }

        # a lap is done when its `party` flag was raised: the target held at the follow distance for follow_hold_s.
        # Runs recorded before the follow distance existed (no follow_hold_rate column) raised the flag by another
        # rule, removed since: the drone came close to the target. Their laps are never reported as held.
        hold = df['follow_hold_rate'] if 'follow_hold_rate' in df.columns else None
        earlier_rule = hold is None
        has_party = 'party' in df.columns
        party_series = df['party'] if has_party else None
        held = bool((party_series > 0).any()) if has_party else (bool((hold >= 1.0).any()) if hold is not None else None)

        has_lap = 'lap_id' in df.columns
        if has_lap and df['lap_id'].nunique() > 1:
            if has_party:
                held_by_lap = df.groupby('lap_id')['party'].apply(lambda x: (x > 0).any())
            elif hold is not None:
                held_by_lap = df.groupby('lap_id')['follow_hold_rate'].apply(lambda x: (x >= 1.0).any())
            else:
                held_by_lap = pd.Series([False] * df['lap_id'].nunique())
            n_held = int(held_by_lap.sum())
            n_laps = int(df['lap_id'].nunique())
            held_summary = f"{n_held}/{n_laps}"
            any_held = n_held > 0
        else:
            held_summary = str(held)
            any_held = held

        in_band   = (dist_any >= d_min) & (dist_any <= d_max)
        too_close = dist_any < d_min
        s['laps'] = {
            'earlier_rule':      earlier_rule,
            'follow_distance_m': follow['follow_distance_m'],
            'min_distance_m':    d_min,
            'max_distance_m':    d_max,
            'held':              any_held,
            'held_summary':      held_summary,
            'hold_rate_max':     round(float(hold.max()), 3) if hold is not None else None,
            'frames_in_band':    int(in_band.sum()),
            'frames_held':       int((party_series > 0).sum()) if has_party else (int((hold >= 1.0).sum()) if hold is not None else None),
            'frames_too_close':  int(too_close.sum()),
        }
        if s['laps']['held'] and not (has_lap and df['lap_id'].nunique() > 1):
            idx = int((party_series > 0).idxmax()) if has_party else int((hold >= 1.0).idxmax())
            s['laps']['frame_held'] = idx
            s['laps']['time_held']  = df['time'].iloc[idx]

        far = dist_any > d_max
        s['phases'] = {
            'far_frames':       int(far.sum()),
            'in_band_frames':   int(in_band.sum()),
            'too_close_frames': int(too_close.sum()),
            'far_pct':          round(100.0 * far.sum() / n, 1),
        }

        s['errors'] = {}
        for axis in ('hor', 'ver', 'fwd'):
            e = df[f'error_{axis}'].abs()
            s['errors'][axis] = {
                'mean': round(float(e.mean()), 3),
                'p95':  round(float(np.percentile(e, 95)), 3),
                'max':  round(float(e.max()), 3),
            }

        ver_edge = int((df['error_ver'].abs() > _VER_EDGE_TH).sum())
        hor_edge = int((df['error_hor'].abs() > _HOR_EDGE_TH).sum())
        s['edge'] = {
            'ver_edge_frames': ver_edge,
            'hor_edge_frames': hor_edge,
            'ver_edge_pct':    round(100.0 * ver_edge / n, 1),
            'hor_edge_pct':    round(100.0 * hor_edge / n, 1),
        }

        vxy = df['set_velocity_XY'].abs()
        vz  = df['set_velocity_Z'].abs()
        s['velocity'] = {
            'xy_mean':       round(float(vxy.mean()), 3),
            'xy_max':        round(float(vxy.max()),  3),
            'z_mean':        round(float(vz.mean()),  3),
            'z_max':         round(float(vz.max()),   3),
            'z_vs_xy_ratio': round(float(vz.mean() / max(vxy.mean(), 1e-6)), 2),
            'z_gt2_frames':  int((vz > 2.0).sum()),
        }

        s['tuner'] = {}
        for axis in ('fwd', 'hor', 'ver'):
            vals = df[f'PID_kp_{axis}']
            s['tuner'][axis] = {
                'kp_start': round(float(vals.iloc[0]),  3),
                'kp_end':   round(float(vals.iloc[-1]), 3),
                'steps':    int((vals.diff().abs() > 1e-4).sum()),
            }
        s['tuner']['expected_firings'] = n // _TUNER_INTERVAL

        if metrics is not None:
            row = metrics.iloc[-1]
            s['final_state'] = {
                'state_hor':            str(row.get('state_hor', '')),
                'state_ver':            str(row.get('state_ver', '')),
                'state_fwd':            str(row.get('state_fwd', '')),
                'centering_misaligned': bool(row.get('centering_misaligned', False)),
                'cve_mean':             round(float(row.get('cve_mean', float('nan'))), 3),
                'cve_declining':        bool(row.get('cve_declining', False)),
            }
        else:
            s['final_state'] = None

        return s

    # ------------------------------------------------------------------------------------------------------------------
    def diagnose(self, folder: Optional[str] = None) -> list:
        folder = self._resolve(folder)
        s = self.summarize(folder)
        if 'error' in s:
            return [f'ERROR: {s["error"]}']

        findings = []
        n  = s['duration_frames']
        lp = s['laps']

        summary_str = lp.get('held_summary', '')
        if lp.get('earlier_rule'):
            findings.append(f'[INFO] recorded before the follow distance: laps done by the earlier rule (the drone came '
                            f'close to the target, removed since): {summary_str}')
        elif '/' in str(summary_str):
            findings.append(f'[INFO] laps held at the follow distance: {summary_str}')
        elif lp.get('held'):
            findings.append(f'[OK]   the target was held at the follow distance: frame {lp.get("frame_held")} ({lp.get("time_held")})')
        elif lp.get('hold_rate_max') is not None:
            pct = round(lp['hold_rate_max'] * 100, 1)
            findings.append(f'[FAIL] the target was NOT held at the follow distance -- the hold reached {pct}% of its time (need 100%)')

        dist_min = s['distance']['dist_min_m']
        if dist_min is not None and not np.isnan(dist_min) and dist_min < lp['min_distance_m']:
            findings.append(f'[FAIL] nearer than the minimum distance: {dist_min} m < {lp["min_distance_m"]:g} m '
                            f'({lp["frames_too_close"]} frames)')

        ver_mean     = s['errors']['ver']['mean']
        ver_edge_n   = s['edge']['ver_edge_frames']
        ver_edge_pct = s['edge']['ver_edge_pct']
        if ver_mean > 0.15:
            findings.append(f'[WARN] error_ver mean={ver_mean:.3f} > 0.15 -- vertical misalignment throttling cmd_fwd '
                            f'({ver_edge_n}/{n} frames = {ver_edge_pct}% in edge-suppress zone)')

        ratio  = s['velocity']['z_vs_xy_ratio']
        z_mean = s['velocity']['z_mean']
        xy_mean= s['velocity']['xy_mean']
        if ratio > 1.5:
            findings.append(f'[WARN] Z dominates XY: {z_mean:.2f} vs {xy_mean:.2f} (ratio {ratio:.1f}x) -- altitude correction outweighs the motion along the nose')

        expected  = s['tuner']['expected_firings']
        kp_fwd_end= s['tuner']['fwd']['kp_end']
        if expected < 5:
            findings.append(f'[WARN] tuner fired only {expected}x ({n} frames / {_TUNER_INTERVAL}) -- too short to converge; kp_fwd={kp_fwd_end:.2f} of 2.50 ceiling')
        elif kp_fwd_end < 1.5:
            findings.append(f'[INFO] kp_fwd={kp_fwd_end:.2f} -- still below 2.50 ceiling, needs longer run to converge')

        far_pct = s['phases']['far_pct']
        if far_pct > 60:
            findings.append(f'[INFO] {far_pct}% frames beyond the follow band (farther than {lp["max_distance_m"]:g} m, target near-invisible)')

        mean_rate = s['size_rate']['mean_px_per_sec']
        last_rate = s['size_rate']['last50_px_per_sec']
        if last_rate > mean_rate * 3 and not lp.get('held'):
            findings.append(f'[INFO] the target was still growing in the frame at the end ({last_rate:.1f} px/s vs mean {mean_rate:.1f} px/s) -- likely cut short')

        fs = s.get('final_state')
        if fs:
            bad = [ax for ax in ('hor', 'ver', 'fwd') if fs.get(f'state_{ax}') not in ('ok', '')]
            if bad:
                findings.append(f'[INFO] final states: ' + ', '.join(f'{ax}={fs["state_" + ax]}' for ax in bad))
            if fs.get('centering_misaligned'):
                findings.append('[INFO] centering_misaligned=True -- flying forward was gated at end')

        df_ext = self._load_pid_ext(folder)
        if df_ext is not None and 'lap_id' in df_ext.columns:
            laps = self.compute_lap_metrics(df_ext)
            laps_n = laps[laps['n_frames'] >= 100]
            if not laps_n.empty and 'far_escape_count' in laps_n.columns:
                total_far   = int(laps_n['far_escape_count'].sum())
                total_close = int(laps_n['close_escape_count'].sum())
                ev_far_mean = laps_n['ev_at_far_escape_mean'].dropna().mean()
                ev_str = f'{ev_far_mean:+.2f}' if not np.isnan(ev_far_mean) else '?'
                if total_far > 0 or total_close > 0:
                    dominant = 'FAR dominant' if total_far >= total_close else 'CLOSE dominant'
                    action   = 'raise kp_ver or slow kp_fwd' if total_far >= total_close else 'raise kd_ver or slow kp_fwd'
                    findings.append(f'[INFO] escapes: {total_far} FAR (diag<10px, ev={ev_str}) / {total_close} CLOSE (diag>=10px) -- {dominant} -> {action}')

        return findings

    # ------------------------------------------------------------------------------------------------------------------
    _LAP_PARAM_COLS = [
        'PID_kp_fwd', 'PID_kp_hor', 'PID_kp_ver',
        'PID_ki_fwd', 'PID_ki_hor', 'PID_ki_ver',
        'PID_kd_fwd', 'PID_kd_hor', 'PID_kd_ver',
        'alpha_filter_fwd', 'alpha_filter_hor', 'alpha_filter_ver',
        'integral_max_fwd', 'integral_max_hor', 'integral_max_ver',
        'max_d_fwd', 'max_d_hor', 'max_d_ver',
    ]

    @staticmethod
    def compute_lap_metrics(df_ext: pd.DataFrame) -> pd.DataFrame:
        """Return one row per lap_id with error stats, escape rate, integral saturation, and PID param snapshot."""
        if df_ext is None or df_ext.empty or 'lap_id' not in df_ext.columns:
            return pd.DataFrame([])

        rows = []
        for lap_id, grp in df_ext.groupby('lap_id', sort=True):
            n = len(grp)
            row: dict = {'lap_id': int(lap_id), 'n_frames': n}

            held = False
            if 'party' in grp.columns:
                held = bool((grp['party'] > 0).any())
            elif 'follow_hold_rate' in grp.columns:
                held = bool((grp['follow_hold_rate'] >= 1.0).any())
            row['held'] = int(held)
            row['held_YN'] = 'Y' if held else 'N'
            if 'target_distance_m' in grp.columns and grp['target_distance_m'].notna().any():
                row['min_distance_m'] = round(float(grp['target_distance_m'].min()), 1)

            if 'dt_raw' in grp.columns:
                row['duration_sec'] = round(float(grp['dt_raw'].sum()), 1)
            else:
                row['duration_sec'] = round(n * 0.05, 1)

            if 'is_escape' in grp.columns:
                row['escape_rate'] = round(float(grp['is_escape'].sum() / n), 3)

            for axis in ('hor', 'ver', 'fwd'):
                col = f'error_{axis}'
                if col in grp.columns:
                    e = grp[col].abs()
                    row[f'mean_error_{axis}'] = round(float(np.nanmean(e)), 3)
                    row[f'std_error_{axis}']  = round(float(np.nanstd(e)),  3)
                    row[f'p95_error_{axis}']  = round(float(np.nanpercentile(e, 95)), 3)

            # frames from the lap's start until the target is first as large as at the follow distance
            if 'diag_filtered' in grp.columns:
                reached = (grp['diag_filtered'] >= _FOLLOW_DEFAULTS['target_diag_px_m'] / _FOLLOW_DEFAULTS['follow_distance_m']).values
                idx = next((i for i, v in enumerate(reached) if v), None)
                row['frames_to_follow_distance'] = int(idx) if idx is not None else n

            # mean command output per axis (distinguishes "not generated" from "suppressed")
            for axis in ('hor', 'ver', 'fwd'):
                col = f'cmd_{axis}'
                if col in grp.columns:
                    row[f'mean_cmd_{axis}'] = round(float(np.nanmean(grp[col].abs())), 3)

            # fraction of frames where |integral| >= integral_max (saturation)
            for axis in ('hor', 'ver', 'fwd'):
                i_col  = f'integral_{axis}'
                mx_col = f'integral_max_{axis}'
                if i_col in grp.columns and mx_col in grp.columns:
                    sat = (grp[i_col].abs() >= grp[mx_col].abs()).sum()
                    row[f'integral_sat_{axis}'] = round(float(sat / n), 3)

            # escape classification: FAR (diag<10px) vs CLOSE (diag>=10px)
            if 'is_escape' in grp.columns and 'diag_filtered' in grp.columns:
                em = (grp['is_escape'] == 1).values
                far_esc, close_esc, ev_far_list = 0, 0, []
                for i in range(len(em) - 1):
                    if not em[i] and em[i + 1]:
                        pre = grp.iloc[i]
                        d = pre['diag_filtered']
                        if not np.isnan(d):
                            if d < 10.0:
                                far_esc += 1
                                ev = pre.get('error_ver', float('nan'))
                                if not np.isnan(ev):
                                    ev_far_list.append(ev)
                            else:
                                close_esc += 1
                row['far_escape_count']      = far_esc
                row['close_escape_count']    = close_esc
                row['ev_at_far_escape_mean'] = round(float(np.mean(ev_far_list)), 3) if ev_far_list else float('nan')

            # PID param snapshot from first row of this lap
            for col in ExperimentAnalyzer._LAP_PARAM_COLS:
                if col in grp.columns:
                    row[col] = round(float(grp[col].iloc[0]), 5)

            rows.append(row)

        return pd.DataFrame(rows)

    # ------------------------------------------------------------------------------------------------------------------
    @staticmethod
    def _flatten(s: dict) -> dict:
        def g(section, key):
            return s.get(section, {}).get(key)
        fs = s.get('final_state') or {}
        return {
            'experiment':          s['experiment'],
            'duration_sec':        s.get('duration_sec'),
            'duration_frames':     s.get('duration_frames'),
            'dist_start_m':        g('distance', 'dist_start_m'),
            'dist_end_m':          g('distance', 'dist_end_m'),
            'dist_min_m':          g('distance', 'dist_min_m'),
            'diag_max_px':         g('distance', 'diag_max_px'),
            'laps_held':           g('laps', 'held_summary') or str(g('laps', 'held')),
            'hold_rate_max':       g('laps', 'hold_rate_max'),
            'frames_in_band':      g('laps', 'frames_in_band'),
            'frames_too_close':    g('laps', 'frames_too_close'),
            'far_pct':             g('phases', 'far_pct'),
            'error_hor_mean':      s.get('errors', {}).get('hor', {}).get('mean'),
            'error_ver_mean':      s.get('errors', {}).get('ver', {}).get('mean'),
            'error_fwd_mean':      s.get('errors', {}).get('fwd', {}).get('mean'),
            'ver_edge_pct':        g('edge', 'ver_edge_pct'),
            'xy_mean':             g('velocity', 'xy_mean'),
            'z_mean':              g('velocity', 'z_mean'),
            'z_vs_xy_ratio':       g('velocity', 'z_vs_xy_ratio'),
            'kp_fwd_end':          s.get('tuner', {}).get('fwd', {}).get('kp_end'),
            'kp_ver_end':          s.get('tuner', {}).get('ver', {}).get('kp_end'),
            'tuner_steps_fwd':     s.get('tuner', {}).get('fwd', {}).get('steps'),
            'tuner_firings':       s.get('tuner', {}).get('expected_firings'),
            'size_rate_mean':      g('size_rate', 'mean_px_per_sec'),
            'size_rate_last50':    g('size_rate', 'last50_px_per_sec'),
            'v_max':               g('config', 'v_max'),
            'v_max_target':        g('config', 'v_max_target'),
            'circuit_target':      g('config', 'circuit_target'),
            'state_fwd':           fs.get('state_fwd'),
            'state_ver':           fs.get('state_ver'),
        }

    def compare(self, folders: list) -> pd.DataFrame:
        rows = []
        for f in folders:
            try:
                rows.append(self._flatten(self.summarize(f)))
            except Exception as e:
                rows.append({'experiment': os.path.basename(f), 'error': str(e)})
        return pd.DataFrame(rows)

    def list_runs(self, n_last: Optional[int] = None,
                   exp_min: Optional[int] = None, exp_max: Optional[int] = None) -> pd.DataFrame:
        entries = sorted([
            os.path.join(self.folder_runs, d)
            for d in os.listdir(self.folder_runs)
            if os.path.isdir(os.path.join(self.folder_runs, d))
               and os.path.isfile(os.path.join(self.folder_runs, d, 'df_PID_ext.csv'))
               and (exp_min is None or exp_max is None or
                    (d.isdigit() and exp_min <= int(d) <= exp_max))
        ])
        if n_last is not None:
            entries = entries[-n_last:]
        rows = []
        for f in entries:
            try:
                rows.append(self._flatten(self.summarize(f)))
            except Exception as e:
                rows.append({'experiment': os.path.basename(f), 'error': str(e)})
        return pd.DataFrame(rows)

    # ------------------------------------------------------------------------------------------------------------------
    def print_summary(self, folder: Optional[str] = None):
        s = self.summarize(folder)
        print(f"\n{'='*60}")
        print(f"Experiment {s['experiment']}  ({s.get('duration_frames')} frames, {s.get('duration_sec')} s)")
        print(f"  {s.get('time_start')} -> {s.get('time_end')}")

        cfg = s.get('config', {})
        print(f"\nConfig:  v_max={cfg.get('v_max')} | v_max_target={cfg.get('v_max_target')} | circuit={cfg.get('circuit_target')}")

        cl = s.get('distance', {})
        lp = s.get('laps', {})
        dist_start = cl.get('dist_start_m')
        if dist_start is not None and not (isinstance(dist_start, float) and np.isnan(dist_start)):
            print(f"\nDistance: {dist_start} m -> {cl.get('dist_end_m')} m  (min {cl.get('dist_min_m')} m)")
        print(f"Diag:    {cl.get('diag_start_px')} -> {cl.get('diag_max_px')} px")
        summary_str = lp.get('held_summary', '')
        if lp.get('earlier_rule'):
            status = f"{summary_str} laps by the earlier rule (the drone came close to the target); today's rule is to hold"
        elif '/' in str(summary_str):
            status = f"{summary_str} laps held"
        else:
            status = f"YES (frame {lp.get('frame_held')})" if lp.get('held') else "NO"
        print(f"Follow:  {status} at {lp.get('follow_distance_m'):g} m ({lp.get('min_distance_m'):g} to {lp.get('max_distance_m'):g} m)"
              f"  |  frames: {lp.get('frames_in_band')} in the band / {lp.get('frames_too_close')} too close")

        ph = s.get('phases', {})
        cr = s.get('size_rate', {})
        print(f"\nPhases:  far={ph.get('far_pct')}%  in the band={ph.get('in_band_frames')}  too close={ph.get('too_close_frames')}")
        print(f"Rate:    mean={cr.get('mean_px_per_sec')} px/s  last50={cr.get('last50_px_per_sec')} px/s")

        err = s.get('errors', {})
        ed  = s.get('edge', {})
        v   = s.get('velocity', {})
        print(f"\nErrors:  hor={err.get('hor',{}).get('mean')}  ver={err.get('ver',{}).get('mean')}  fwd={err.get('fwd',{}).get('mean')}")
        print(f"Edge:    ver={ed.get('ver_edge_frames')} frames ({ed.get('ver_edge_pct')}%)  hor={ed.get('hor_edge_frames')} ({ed.get('hor_edge_pct')}%)")
        print(f"Veloc:   XY={v.get('xy_mean')}  Z={v.get('z_mean')}  Z/XY={v.get('z_vs_xy_ratio')}  |Z|>2: {v.get('z_gt2_frames')} frames")

        t = s.get('tuner', {})
        print(f"\nTuner ({t.get('expected_firings')} firings):")
        for ax in ('fwd', 'hor', 'ver'):
            td = t.get(ax, {})
            print(f"  kp_{ax}: {td.get('kp_start')} -> {td.get('kp_end')}  ({td.get('steps')} steps)")

        fs = s.get('final_state')
        if fs:
            print(f"\nStates:  fwd={fs.get('state_fwd')}  hor={fs.get('state_hor')}  ver={fs.get('state_ver')}  "
                  f"misaligned={fs.get('centering_misaligned')}  CVE={fs.get('cve_mean')}")

        df_ext = self._load_pid_ext(s['folder'])
        df_laps = self.compute_lap_metrics(df_ext)
        if not df_laps.empty:
            lap_cols = [c for c in ['lap_id', 'duration_sec', 'held_YN', 'min_distance_m', 'escape_rate',
                                    'mean_error_hor', 'mean_error_ver', 'mean_error_fwd',
                                    'frames_to_follow_distance'] if c in df_laps.columns]
            print(f"\nLaps ({len(df_laps)} total):")
            print(df_laps[lap_cols].to_string(index=False))

        print(f"\nDiagnosis:")
        for finding in self.diagnose(s['folder']):
            print(f"  {finding}")
        print()

    def print_list(self, n_last: Optional[int] = None):
        df = self.list_runs(n_last=n_last)
        cols = ['experiment', 'duration_sec', 'dist_start_m', 'dist_min_m',
                'laps_held', 'far_pct', 'error_ver_mean',
                'z_vs_xy_ratio', 'kp_fwd_end', 'size_rate_last50']
        cols = [c for c in cols if c in df.columns]
        print(df[cols].to_string(index=False))

    # ------------------------------------------------------------------------------------------------------------------
    def print_lap_telemetry_table(self, folder: Optional[str] = None):
        folder = self._resolve(folder)
        df_ext = self._load_pid_ext(folder)
        df_int = self._load_pid_int(folder)
        if df_ext is None or df_int is None:
            return

        lap_stats = []
        for lap in sorted(df_ext['lap_id'].unique()):
            if lap == 0:
                continue
                
            grp_ext = df_ext[df_ext.lap_id == lap].reset_index(drop=True)
            grp_int = df_int[df_int.lap_id == lap].reset_index(drop=True)
            
            duration = grp_ext['dt_raw'].sum() if 'dt_raw' in grp_ext.columns else len(grp_ext) * 0.05
            tot_frames = len(grp_ext)
            
            tracking_grp = grp_ext[grp_ext.is_escape == 0] if 'is_escape' in grp_ext.columns else grp_ext
            track_frames = len(tracking_grp)
            
            escape_rate = (grp_ext['is_escape'] > 0).mean() * 100 if 'is_escape' in grp_ext.columns else 0.0
            mean_err_ver = tracking_grp['error_ver'].mean() if track_frames > 0 and 'error_ver' in tracking_grp.columns else np.nan
            std_err_ver = tracking_grp['error_ver'].std() if track_frames > 0 and 'error_ver' in tracking_grp.columns else np.nan
            mean_err_ver_raw = tracking_grp['error_ver_raw'].mean() if track_frames > 0 and 'error_ver_raw' in grp_ext.columns else np.nan
            
            mean_z = grp_int['z'].mean() if len(grp_int) > 0 and 'z' in grp_int.columns else np.nan
            max_z = grp_int['z'].max() if len(grp_int) > 0 and 'z' in grp_int.columns else np.nan
            
            peaks = count_peaks(tracking_grp['error_ver']) if track_frames > 0 and 'error_ver' in tracking_grp.columns else 0
            
            mean_pitch_deg = np.rad2deg(tracking_grp['pitch_rad'].mean()) if track_frames > 0 and 'pitch_rad' in tracking_grp.columns else np.nan
            lap_held = int((grp_ext['party'] > 0).any()) if 'party' in grp_ext.columns else 0
            
            lap_stats.append({
                'Lap ID': int(lap),
                'Duration (s)': duration,
                'Escape Rate (%)': escape_rate,
                'Tracking Frames': track_frames,
                'Mean Err Ver': mean_err_ver,
                'Std Err Ver': std_err_ver,
                'Mean Err Ver Raw': mean_err_ver_raw,
                'Mean Z (m)': mean_z,
                'Max Z (m)': max_z,
                'Peaks': peaks,
                'Mean Pitch (deg)': mean_pitch_deg,
                'Held': lap_held
            })

        if lap_stats:
            df_stats = pd.DataFrame(lap_stats).round(3)
            print("\n### Lap-by-Lap Metrics Table")
            try:
                print(df_stats.to_markdown(index=False))
            except Exception:
                print(df_stats.to_string(index=False))

    # ------------------------------------------------------------------------------------------------------------------
    def plot_vertical_oscillations(self, folder: Optional[str] = None) -> str:
        folder = self._resolve(folder)
        run_id = os.path.basename(folder)
        df_ext = self._load_pid_ext(folder)
        df_int = self._load_pid_int(folder)

        if df_ext is None or df_int is None:
            raise FileNotFoundError(f"Telemetry CSV files not found or empty in {folder}.")

        df_ext_clean = df_ext[df_ext.lap_id > 0].reset_index(drop=True)
        df_int_clean = df_int[df_int.lap_id > 0].reset_index(drop=True)

        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), dpi=150, sharex=True)
        plt.style.use('seaborn-v0_8-whitegrid')

        # Plot Vertical Errors
        if 'error_ver_raw' in df_ext_clean.columns:
            ax1.plot(df_ext_clean.index, df_ext_clean['error_ver_raw'], label='Raw Vertical Target Position', color='#00cec9', alpha=0.5, linewidth=1.0)
        ax1.plot(df_ext_clean.index, df_ext_clean['error_ver'], label='Compensated Vertical Error (PID input)', color='#0984e3', alpha=0.9, linewidth=1.5)
        ax1.axhline(0, color='gray', linestyle='--', linewidth=0.8)

        # Highlight lap boundaries
        lap_edges = df_ext_clean.drop_duplicates(subset=['lap_id'], keep='first').index
        for edge in lap_edges:
            ax1.axvline(edge, color='purple', linestyle=':', alpha=0.5, linewidth=1.0)
            if edge > 0:
                lap_id = df_ext_clean['lap_id'].iloc[edge]
                ax1.text(edge + 50, 0.4, f'Lap {lap_id}', color='purple', fontsize=8, alpha=0.8)

        ax1.set_title(f'Vertical Error Telemetry Timeline (Exp {run_id})', fontsize=14, fontweight='bold', pad=10)
        ax1.set_ylabel('Vertical Error (Image Coords)', fontsize=11)
        ax1.legend(loc='upper right', frameon=True, facecolor='white', edgecolor='lightgray', fontsize=9)
        ax1.set_ylim(-0.5, 0.5)

        # Plot Drone Altitude vs Target Altitude
        ax2.plot(df_int_clean.index, df_int_clean['z'], label='Drone Altitude (Z)', color='#6c5ce7', alpha=0.9, linewidth=1.5)
        ax2.axhline(12.0, color='red', linestyle='--', linewidth=1.2, label='Target Altitude (12.0 m)')
        ax2.axhline(18.0, color='green', linestyle=':', linewidth=1.2, label='Desired Drone Altitude (18.0 m)')

        lap_edges_int = df_int_clean.drop_duplicates(subset=['lap_id'], keep='first').index
        for edge in lap_edges_int:
            ax2.axvline(edge, color='purple', linestyle=':', alpha=0.5, linewidth=1.0)

        ax2.set_title(f'Drone Altitude Timeline (Exp {run_id})', fontsize=14, fontweight='bold', pad=10)
        ax2.set_ylabel('Altitude Z (meters)', fontsize=11)
        ax2.set_xlabel('Step / Frame Index', fontsize=11)
        ax2.legend(loc='lower right', frameon=True, facecolor='white', edgecolor='lightgray', fontsize=9)
        ax2.set_ylim(0, 30)

        plt.tight_layout()
        output_path = os.path.join(folder, "vertical_oscillations.png")
        plt.savefig(output_path, bbox_inches='tight')
        plt.close()
        print(f"Oscillations plot saved successfully to {output_path}")
        return output_path

    # ------------------------------------------------------------------------------------------------------------------
    def plot_scientific(self, folder: Optional[str] = None):
        folder = self._resolve(folder)
        df_ext = self._load_pid_ext(folder)
        df_int = self._load_pid_int(folder)
        df_track = self._load_track2(folder)
        output_prefix = os.path.join(folder, 'scientific')

        plt.style.use('seaborn-v0_8-whitegrid')

        # 1. 3D Trajectory
        # Prefer df_track2.csv if available because it contains high-fidelity target coordinates
        if df_track is not None and df_int is not None and 'frame_id' in df_track.columns and 'frame_id' in df_int.columns and 'lap_id' in df_int.columns:
            df_traj_source = pd.merge(df_track, df_int[['frame_id', 'lap_id']], on='frame_id', how='left')
        else:
            df_traj_source = df_track if df_track is not None else df_int

        if df_traj_source is not None and 'x' in df_traj_source.columns and 'x_trg' in df_traj_source.columns:
            # Filter out takeoff/search phase (lap_id == 0) and filter for a single clean lap if multiple laps exist
            if 'lap_id' in df_traj_source.columns and (df_traj_source['lap_id'] > 0).any():
                available_laps = df_traj_source['lap_id'].dropna().unique()
                # Default to Lap 2 if available (usually the first clean complete lap), otherwise the first active lap
                lap_to_plot = 2 if 2 in available_laps else (available_laps[available_laps > 0][0] if (available_laps > 0).any() else 1)
                df_plot = df_traj_source[df_traj_source['lap_id'] == lap_to_plot].reset_index(drop=True).copy()
                title_suffix = f" (Lap {lap_to_plot} - Clean View)"
            else:
                df_plot = df_traj_source.reset_index(drop=True).copy()
                title_suffix = ""

            # Remove rows where target position is logged as absolute 0 (which distorts the plot scale)
            df_plot = df_plot[(df_plot['x_trg'] != 0.0) & (df_plot['y_trg'] != 0.0)].reset_index(drop=True)

            if not df_plot.empty:
                # Align Z coordinate frames (Drone is desired to be 6m above target in steady state)
                drone_z_mean = df_plot['z'].mean()
                target_z_mean = df_plot['z_trg'].mean()
                z_shift = (drone_z_mean - 6.0) - target_z_mean
                df_plot['z_trg_aligned'] = df_plot['z_trg'] + z_shift

                fig = plt.figure(figsize=(10, 8), dpi=300)
                ax = fig.add_subplot(111, projection='3d')
                
                # Plot single lap with modern colors
                ax.plot(df_plot['x_trg'], df_plot['y_trg'], df_plot['z_trg_aligned'], 
                        label='Target Path (Moving)', color='#ff4757', linestyle='--', linewidth=2.5)
                ax.plot(df_plot['x'], df_plot['y'], df_plot['z'], 
                        label='Drone Path', color='#2f3542', linewidth=2)
                
                ax.scatter(df_plot['x_trg'].iloc[0], df_plot['y_trg'].iloc[0], df_plot['z_trg_aligned'].iloc[0], 
                           color='#ff4757', marker='o', s=120, label='Target Start')
                ax.scatter(df_plot['x'].iloc[0], df_plot['y'].iloc[0], df_plot['z'].iloc[0], 
                           color='#2f3542', marker='^', s=120, label='Drone Start')
                
                ax.set_title(f'3D Trajectory of the Follow Flight{title_suffix}', fontsize=14, fontweight='bold', pad=20)
                ax.set_xlabel('X Coordinate (m)', fontsize=11, labelpad=10)
                ax.set_ylabel('Y Coordinate (m)', fontsize=11, labelpad=10)
                ax.set_zlabel('Z Coordinate (m)', fontsize=11, labelpad=10)
                ax.grid(True, linestyle=':', alpha=0.5)
                ax.legend(loc='upper right', fontsize=10)

                # Set correct limits enclosing both paths
                x_min = min(df_plot['x'].min(), df_plot['x_trg'].min())
                x_max = max(df_plot['x'].max(), df_plot['x_trg'].max())
                y_min = min(df_plot['y'].min(), df_plot['y_trg'].min())
                y_max = max(df_plot['y'].max(), df_plot['y_trg'].max())
                z_min = min(df_plot['z'].min(), df_plot['z_trg_aligned'].min())
                z_max = max(df_plot['z'].max(), df_plot['z_trg_aligned'].max())

                ax.set_xlim(x_min - 15, x_max + 15)
                ax.set_ylim(y_min - 15, y_max + 15)
                ax.set_zlim(0, z_max + 10)

                # Clean pane colors for publication-ready look
                ax.xaxis.set_pane_color((0.98, 0.98, 0.98, 1.0))
                ax.yaxis.set_pane_color((0.98, 0.98, 0.98, 1.0))
                ax.zaxis.set_pane_color((0.98, 0.98, 0.98, 1.0))

                plt.tight_layout()
                plt.savefig(output_prefix + '_trajectory_3d.pdf', bbox_inches='tight')
                plt.savefig(output_prefix + '_trajectory_3d.png', bbox_inches='tight')
                plt.close()
                print(f"Saved 3D trajectory plot to: {output_prefix}_trajectory_3d.pdf/png")
            else:
                print("No valid target coordinates found in trajectory source, skipping 3D plot.")
        else:
            print("Missing trajectory data columns, skipping 3D trajectory plot.")


        # 2. Tracking Errors
        if df_ext is not None and 'error_hor' in df_ext.columns:
            df_clean = df_ext.dropna(subset=['error_hor', 'error_ver', 'error_fwd'])
            time_series = np.arange(len(df_clean)) * 0.05
            fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, dpi=300)
            
            # Horizontal Error
            axes[0].plot(time_series, df_clean['error_hor'], color='darkred', label='Horizontal Error')
            if 'PID_tol_hor' in df_clean.columns:
                axes[0].axhline(y=df_clean['PID_tol_hor'].iloc[0], color='gray', linestyle=':', label='Tolerance')
                axes[0].axhline(y=-df_clean['PID_tol_hor'].iloc[0], color='gray', linestyle=':')
            axes[0].set_ylabel('Horiz. Error (normalized)', fontsize=10)
            axes[0].grid(True, linestyle=':', alpha=0.6)
            axes[0].legend(loc='upper right')

            # Vertical Error
            axes[1].plot(time_series, df_clean['error_ver'], color='darkgreen', label='Vertical Error')
            if 'PID_tol_ver' in df_clean.columns:
                axes[1].axhline(y=df_clean['PID_tol_ver'].iloc[0], color='gray', linestyle=':', label='Tolerance')
                axes[1].axhline(y=-df_clean['PID_tol_ver'].iloc[0], color='gray', linestyle=':')
            axes[1].set_ylabel('Vert. Error (normalized)', fontsize=10)
            axes[1].grid(True, linestyle=':', alpha=0.6)
            axes[1].legend(loc='upper right')

            # Forward Error
            axes[2].plot(time_series, df_clean['error_fwd'], color='darkblue', label='Forward Error')
            if 'PID_tol_fwd' in df_clean.columns:
                axes[2].axhline(y=df_clean['PID_tol_fwd'].iloc[0], color='gray', linestyle=':', label='Tolerance')
                axes[2].axhline(y=-df_clean['PID_tol_fwd'].iloc[0], color='gray', linestyle=':')
            axes[2].set_ylabel('Fwd Error (normalized)', fontsize=10)
            axes[2].set_xlabel('Time (s)', fontsize=12)
            axes[2].grid(True, linestyle=':', alpha=0.6)
            axes[2].legend(loc='upper right')

            plt.suptitle('Camera-Frame Tracking Errors over Time', fontsize=14, fontweight='bold', y=0.95)
            plt.tight_layout()
            plt.savefig(output_prefix + '_tracking_errors.pdf', bbox_inches='tight')
            plt.savefig(output_prefix + '_tracking_errors.png', bbox_inches='tight')
            plt.close()
            print(f"Saved tracking errors plot to: {output_prefix}_tracking_errors.pdf/png")
        else:
            print("Missing tracking error data, skipping error time-series plot.")

        # 3. PID Gains Evolution
        if df_ext is not None and 'PID_kp_hor' in df_ext.columns:
            df_clean = df_ext.dropna(subset=['PID_kp_hor'])
            time_series = np.arange(len(df_clean)) * 0.05
            fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, dpi=300)

            # Horizontal Axis Gains
            axes[0].plot(time_series, df_clean['PID_kp_hor'], color='red', label='$K_p$ Horizontal', linewidth=1.5)
            if 'PID_kd_hor' in df_clean.columns:
                axes[0].plot(time_series, df_clean['PID_kd_hor'], color='orange', label='$K_d$ Horizontal', linewidth=1.5)
            axes[0].set_ylabel('Horizontal Gains', fontsize=10)
            axes[0].grid(True, linestyle=':', alpha=0.6)
            axes[0].legend(loc='upper left')

            # Vertical Axis Gains
            axes[1].plot(time_series, df_clean['PID_kp_ver'], color='green', label='$K_p$ Vertical', linewidth=1.5)
            if 'PID_kd_ver' in df_clean.columns:
                axes[1].plot(time_series, df_clean['PID_kd_ver'], color='teal', label='$K_d$ Vertical', linewidth=1.5)
            axes[1].set_ylabel('Vertical Gains', fontsize=10)
            axes[1].grid(True, linestyle=':', alpha=0.6)
            axes[1].legend(loc='upper left')

            # Forward Axis Gains
            axes[2].plot(time_series, df_clean['PID_kp_fwd'], color='blue', label='$K_p$ Forward', linewidth=1.5)
            if 'PID_kd_fwd' in df_clean.columns:
                axes[2].plot(time_series, df_clean['PID_kd_fwd'], color='purple', label='$K_d$ Forward', linewidth=1.5)
            axes[2].set_ylabel('Forward Gains', fontsize=10)
            axes[2].set_xlabel('Time (s)', fontsize=12)
            axes[2].grid(True, linestyle=':', alpha=0.6)
            axes[2].legend(loc='upper left')

            plt.suptitle('Adaptive PID Gain Evolution (Kp & Kd Dynamics)', fontsize=14, fontweight='bold', y=0.95)
            plt.tight_layout()
            plt.savefig(output_prefix + '_pid_evolution.pdf', bbox_inches='tight')
            plt.savefig(output_prefix + '_pid_evolution.png', bbox_inches='tight')
            plt.close()
            print(f"Saved PID parameter evolution plot to: {output_prefix}_pid_evolution.pdf/png")
        else:
            print("Missing PID parameter data, skipping parameter evolution plot.")

    # ------------------------------------------------------------------------------------------------------------------
    def plot_outer_loop_convergence(self, exp_min: Optional[int] = None, exp_max: Optional[int] = None):
        df_runs = self.list_runs(exp_min=exp_min, exp_max=exp_max)
        if df_runs.empty:
            print("No valid runs found in shared_runs/ with df_PID_ext.csv.")
            return

        # Clean up error rows and sort by experiment ID numerically if possible
        df_runs = df_runs[df_runs['error_hor_mean'].notna()]
        if df_runs.empty:
            print("No runs with valid error metrics found.")
            return

        def try_int(val):
            try:
                return int(val)
            except ValueError:
                return val

        df_runs['exp_num'] = df_runs['experiment'].apply(try_int)
        try:
            df_runs = df_runs.sort_values(by='exp_num').reset_index(drop=True)
        except TypeError:
            df_runs = df_runs.sort_values(by='experiment').reset_index(drop=True)

        print("\nFound runs for convergence analysis:")
        print(df_runs[['experiment', 'error_hor_mean', 'error_ver_mean', 'kp_fwd_end']])

        fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True, dpi=300)
        plt.style.use('seaborn-v0_8-whitegrid')

        iterations = df_runs['experiment']

        # Panel 1: Tracking Error Convergence (RMSE)
        axes[0].plot(iterations, df_runs['error_hor_mean'], marker='o', linewidth=2, color='darkred', label='Horizontal Mean Error')
        axes[0].plot(iterations, df_runs['error_ver_mean'], marker='s', linewidth=2, color='darkgreen', label='Vertical Mean Error')
        axes[0].plot(iterations, df_runs['error_fwd_mean'], marker='^', linewidth=2, color='darkblue', label='Forward Mean Error')
        axes[0].set_ylabel('Mean Tracking Error', fontsize=11)
        axes[0].set_title('Outer-Loop Convergence: Error Reduction Across Agent Iterations', fontsize=13, fontweight='bold')
        axes[0].grid(True, linestyle=':', alpha=0.6)
        axes[0].legend(loc='best')

        # Panel 2: Parameter Gains Evolution
        axes[1].plot(iterations, df_runs['kp_fwd_end'], marker='o', linewidth=2, color='blue', label='$K_p$ Forward (final)')
        if 'kp_ver_end' in df_runs.columns:
            axes[1].plot(iterations, df_runs['kp_ver_end'], marker='x', linewidth=2, color='purple', label='$K_p$ Vertical (final)')
        axes[1].set_ylabel('Tuned Proportional Gains ($K_p$)', fontsize=11)
        axes[1].set_title('Evolution of Selected Control Gains Across Iterations', fontsize=13, fontweight='bold')
        axes[1].grid(True, linestyle=':', alpha=0.6)
        axes[1].legend(loc='best')

        # Panel 3: Laps Held & Mission Stats
        def parse_success_rate(val):
            if pd.isna(val):
                return 0.0
            val = str(val).strip()
            if '/' in val:
                parts = val.split('/')
                try:
                    return float(parts[0]) / float(parts[1])
                except (ValueError, ZeroDivisionError):
                    return 0.0
            if val.lower() == 'true':
                return 1.0
            if val.lower() == 'false':
                return 0.0
            try:
                return float(val)
            except ValueError:
                return 0.0

        success_rate = df_runs['laps_held'].apply(parse_success_rate) * 100.0
        axes[2].bar(iterations, success_rate, color='teal', alpha=0.6, width=0.4, label='Laps Done (%)')
        if 'far_pct' in df_runs.columns:
            axes[2].plot(iterations, df_runs['far_pct'], marker='d', color='orange', linewidth=2, label='Time in Far Zone (%)')
        axes[2].set_ylabel('Percentage (%)', fontsize=11)
        axes[2].set_xlabel('Outer-Loop Agent Iteration (Experiment ID)', fontsize=12)
        axes[2].set_title('Tracking Quality & Mission Success Rate', fontsize=13, fontweight='bold')
        axes[2].set_ylim(0, 105)
        axes[2].grid(True, linestyle=':', alpha=0.6)
        axes[2].legend(loc='best')

        plt.tight_layout()
        plot_path = os.path.join(self.folder_runs, 'outer_loop_convergence')
        plt.savefig(plot_path + '.pdf', bbox_inches='tight')
        plt.savefig(plot_path + '.png', bbox_inches='tight')
        plt.close()
        print(f"Convergence plots saved to: {plot_path}.pdf/png")

# ----------------------------------------------------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="Unified Experiment Analysis and Plotting Tool")
    parser.add_argument("runs_dir", nargs="?", default="shared_runs",
                        help="Path to the directory containing all experiment runs (default: shared_runs).")
    parser.add_argument("--run_id", type=str, default=None,
                        help="Specific run ID (folder name) to analyze. If not specified, defaults to the latest run.")
    parser.add_argument("--scientific", action="store_true",
                        help="Generate scientific plots (3D trajectory, tracking error, PID gain evolution).")
    parser.add_argument("--convergence", action="store_true",
                        help="Generate outer loop convergence plots across all runs.")
    parser.add_argument("--exp-min", type=int, default=None,
                        help="Restrict convergence plots to experiment IDs >= this value.")
    parser.add_argument("--exp-max", type=int, default=None,
                        help="Restrict convergence plots to experiment IDs <= this value.")
    parser.add_argument("--all", action="store_true",
                        help="Perform all actions: summary, oscillations, scientific, and convergence plots.")
    parser.add_argument("command", nargs="?", default=None,
                        help="Backward compatibility subcommand (list, laps) or a specific run ID.")
    parser.add_argument("command_arg", nargs="?", default=None,
                        help="Argument for backward compatibility commands (e.g. N for list, folder for laps).")

    args = parser.parse_args()

    runs_dir = resolve_runs_dir(args.runs_dir)
    if not os.path.exists(runs_dir):
        print(f"Error: Runs directory '{runs_dir}' not found.")
        sys.exit(1)

    A = ExperimentAnalyzer(runs_dir)

    # 1. Check for legacy positional subcommands
    if args.command == 'list':
        n_last = int(args.command_arg) if args.command_arg else None
        A.print_list(n_last=n_last)
        return
    elif args.command == 'laps':
        folder = args.command_arg
        df_ext = ExperimentAnalyzer._load_pid_ext(A._resolve(folder))
        df_laps = ExperimentAnalyzer.compute_lap_metrics(df_ext)
        if df_laps.empty:
            print('No lap data found (lap_id column missing or df_PID_ext.csv empty)')
        else:
            print(df_laps.to_string(index=False))
        return
    elif args.command is not None and args.run_id is None:
        # If command is set and isn't list/laps, treat it as run_id (compatibility with: py utils_experiment_analysis.py runs_dir exp_folder)
        target_run = args.command
    else:
        target_run = args.run_id

    # Determine actions to execute
    run_all = args.all
    run_scientific = args.scientific or run_all
    run_convergence = args.convergence or run_all
    # By default (no specific plotting flags) we run summary print + oscillations plot
    run_default = not (args.scientific or args.convergence) or run_all

    if run_default:
        try:
            A.print_summary(folder=target_run)
            A.print_lap_telemetry_table(folder=target_run)
            A.plot_vertical_oscillations(folder=target_run)
        except Exception as e:
            print(f"Error performing default run analysis/plotting: {e}")

    if run_scientific:
        try:
            A.plot_scientific(folder=target_run)
        except Exception as e:
            print(f"Error performing scientific plotting: {e}")

    if run_convergence:
        try:
            A.plot_outer_loop_convergence(exp_min=args.exp_min, exp_max=args.exp_max)
        except Exception as e:
            print(f"Error performing convergence plotting: {e}")

if __name__ == '__main__':
    main()
