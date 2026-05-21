import os
import re
import sys
import numpy as np
import pandas as pd
from typing import Optional

# --- domain constants (mirrors source code) ---
_HOR_EDGE_TH          = 0.25   # utils_PID_05_follow.py
_VER_EDGE_TH          = 0.25
_CENTERING_MISALIGN   = 0.15   # utils_PID_reporting.py
_TUNER_INTERVAL       = 100    # frames between tuner calls
_TH_DIAG_CODE_DEFAULT = 200    # PID_params_follow_me.py default

_CONFIG_KEYS = [
    'v_max', 'v_max_target', 'circuit_target', 'mission',
    'th_diag_switch_to_follow', 'th_diag_switch_to_catch',
    'n_frames_mode_switch', 'tol_hit_dist_meters', 'cam_pitch_deg',
]
_PID_KEYS = [
    'PID_kp_fwd', 'PID_kp_hor', 'PID_kp_ver',
    'PID_kd_fwd', 'PID_kd_hor', 'PID_kd_ver',
    'th_diag', 'th_intercept_started', 'th_intercept_complete',
    'alpha_filter', 'alpha_filter_fwd',
]

# ----------------------------------------------------------------------------------------------------------------------
class ExperimentAnalyzer:

    def __init__(self, folder_runs: str):
        self.folder_runs = os.path.normpath(folder_runs)

    # ------------------------------------------------------------------------------------------------------------------
    @property
    def latest_folder(self) -> str:
        entries = sorted([
            e for e in os.listdir(self.folder_runs)
            if os.path.isdir(os.path.join(self.folder_runs, e))
        ])
        if not entries:
            raise FileNotFoundError(f'No subfolders in {self.folder_runs}')
        return os.path.join(self.folder_runs, entries[-1])

    def _resolve(self, folder: Optional[str]) -> str:
        return os.path.normpath(folder) if folder is not None else self.latest_folder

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
        th_complete = pid.get('th_intercept_complete', float('nan'))
        th_started  = pid.get('th_intercept_started',  float('nan'))

        s['closing'] = {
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
        s['closing_rate'] = {
            'mean_px_per_sec':   _safe_nanmean(d_diag),
            'last50_px_per_sec': _safe_nanmean(d_diag_tail),
        }

        irr = df['intercept_ready_rate'] if 'intercept_ready_rate' in df.columns else None
        s['intercept'] = {
            'th_started':       th_started,
            'th_complete':      th_complete,
            'started_reached':  bool((irr > 0).any())   if irr is not None else None,
            'complete_reached': bool((irr >= 1.0).any()) if irr is not None else None,
            'rate_max':         round(float(irr.max()), 3) if irr is not None else None,
            'frames_started':   int((irr > 0).sum())    if irr is not None else None,
            'frames_complete':  int((irr >= 1.0).sum()) if irr is not None else None,
        }
        if irr is not None and s['intercept']['complete_reached']:
            idx = int((irr >= 1.0).idxmax())
            s['intercept']['frame_complete'] = idx
            s['intercept']['time_complete']  = df['time'].iloc[idx]

        th_follow = float(cfg.get('th_diag_switch_to_follow', 80))
        th_catch  = float(cfg.get('th_diag_switch_to_catch',  40))
        s['phases'] = {
            'far_frames':         int((diag < th_catch).sum()),
            'approaching_frames': int(((diag >= th_catch) & (diag < th_follow)).sum()),
            'close_frames':       int(((diag >= th_follow) & (diag < th_complete)).sum()) if not np.isnan(th_complete) else None,
            'intercept_frames':   int((diag >= th_complete).sum())                        if not np.isnan(th_complete) else None,
            'far_pct':            round(100.0 * (diag < th_catch).sum() / n, 1),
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
        s = self.summarize(folder)
        if 'error' in s:
            return [f'ERROR: {s["error"]}']

        findings = []
        n  = s['duration_frames']
        ic = s['intercept']

        if ic.get('rate_max') is not None:
            if ic.get('complete_reached'):
                findings.append(f'[OK]   intercept_complete at frame {ic.get("frame_complete")} ({ic.get("time_complete")})')
            else:
                pct = round(ic['rate_max'] * 100, 1)
                findings.append(f'[FAIL] intercept_complete NOT reached -- intercept_ready_rate peaked at {pct}% (need 100%)')
            th_diag_saved = s['pid_final'].get('th_diag')
            if th_diag_saved is not None and abs(th_diag_saved - _TH_DIAG_CODE_DEFAULT) > 5:
                findings.append(f'[WARN] th_diag mismatch: saved={th_diag_saved:.0f}, code default={_TH_DIAG_CODE_DEFAULT} -- th_intercept_complete may be miscalibrated')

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
            findings.append(f'[WARN] Z dominates XY: {z_mean:.2f} vs {xy_mean:.2f} (ratio {ratio:.1f}x) -- altitude correction outweighs forward pursuit')

        expected  = s['tuner']['expected_firings']
        kp_fwd_end= s['tuner']['fwd']['kp_end']
        if expected < 5:
            findings.append(f'[WARN] tuner fired only {expected}x ({n} frames / {_TUNER_INTERVAL}) -- too short to converge; kp_fwd={kp_fwd_end:.2f} of 2.50 ceiling')
        elif kp_fwd_end < 1.5:
            findings.append(f'[INFO] kp_fwd={kp_fwd_end:.2f} -- still below 2.50 ceiling, needs longer run to converge')

        far_pct = s['phases']['far_pct']
        if far_pct > 60:
            findings.append(f'[INFO] {far_pct}% frames in far zone (catch mode, target near-invisible)')

        mean_rate = s['closing_rate']['mean_px_per_sec']
        last_rate = s['closing_rate']['last50_px_per_sec']
        if last_rate > mean_rate * 3 and not ic.get('complete_reached'):
            findings.append(f'[INFO] closing accelerating at end ({last_rate:.1f} px/s vs mean {mean_rate:.1f} px/s) -- likely cut short')

        dist_end = s['closing']['dist_end_m']
        if dist_end is not None and not np.isnan(dist_end) and dist_end < 5.0 and not ic.get('complete_reached'):
            findings.append(f'[WARN] physically {dist_end} m away but intercept not declared -- th_intercept_complete pixel threshold may not match scene scale')

        fs = s.get('final_state')
        if fs:
            bad = [ax for ax in ('hor', 'ver', 'fwd') if fs.get(f'state_{ax}') not in ('ok', '')]
            if bad:
                findings.append(f'[INFO] final states: ' + ', '.join(f'{ax}={fs["state_" + ax]}' for ax in bad))
            if fs.get('centering_misaligned'):
                findings.append('[INFO] centering_misaligned=True -- forward pursuit was gated at end')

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

            if 'is_escape' in grp.columns:
                row['escape_rate'] = round(float(grp['is_escape'].sum() / n), 3)

            for axis in ('hor', 'ver', 'fwd'):
                col = f'error_{axis}'
                if col in grp.columns:
                    e = grp[col].abs()
                    row[f'mean_error_{axis}'] = round(float(np.nanmean(e)), 3)
                    row[f'std_error_{axis}']  = round(float(np.nanstd(e)),  3)
                    row[f'p95_error_{axis}']  = round(float(np.nanpercentile(e, 95)), 3)

            # frames from lap start until diag_filtered first exceeds 80px (drone locked on)
            if 'diag_filtered' in grp.columns:
                locked = (grp['diag_filtered'] > 80).values
                idx = next((i for i, v in enumerate(locked) if v), None)
                row['lock_on_frames'] = int(idx) if idx is not None else n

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
            'dist_start_m':        g('closing', 'dist_start_m'),
            'dist_end_m':          g('closing', 'dist_end_m'),
            'dist_min_m':          g('closing', 'dist_min_m'),
            'diag_max_px':         g('closing', 'diag_max_px'),
            'intercept_complete':  g('intercept', 'complete_reached'),
            'intercept_rate_max':  g('intercept', 'rate_max'),
            'intercept_frames_started': g('intercept', 'frames_started'),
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
            'closing_rate_mean':   g('closing_rate', 'mean_px_per_sec'),
            'closing_rate_last50': g('closing_rate', 'last50_px_per_sec'),
            'v_max':               g('config', 'v_max'),
            'v_max_target':        g('config', 'v_max_target'),
            'circuit_target':      g('config', 'circuit_target'),
            'state_fwd':           fs.get('state_fwd'),
            'state_ver':           fs.get('state_ver'),
            'th_diag_saved':       g('pid_final', 'th_diag'),
        }

    def compare(self, folders: list) -> pd.DataFrame:
        rows = []
        for f in folders:
            try:
                rows.append(self._flatten(self.summarize(f)))
            except Exception as e:
                rows.append({'experiment': os.path.basename(f), 'error': str(e)})
        return pd.DataFrame(rows)

    def list_runs(self, n_last: Optional[int] = None) -> pd.DataFrame:
        entries = sorted([
            os.path.join(self.folder_runs, d)
            for d in os.listdir(self.folder_runs)
            if os.path.isdir(os.path.join(self.folder_runs, d))
               and os.path.isfile(os.path.join(self.folder_runs, d, 'df_PID_ext.csv'))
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

        cl = s.get('closing', {})
        ic = s.get('intercept', {})
        dist_start = cl.get('dist_start_m')
        if dist_start is not None and not (isinstance(dist_start, float) and np.isnan(dist_start)):
            print(f"\nClosing: {dist_start} m -> {cl.get('dist_end_m')} m  (min {cl.get('dist_min_m')} m)")
        print(f"Diag:    {cl.get('diag_start_px')} -> {cl.get('diag_max_px')} px")
        if ic.get('rate_max') is not None:
            rate_pct = round(ic['rate_max'] * 100, 1)
            status = f"YES (frame {ic.get('frame_complete')})" if ic.get('complete_reached') else f"NO (rate peaked {rate_pct}%)"
            print(f"Intercept: {status}  |  frames: {ic.get('frames_started')} started / {ic.get('frames_complete')} complete")

        ph = s.get('phases', {})
        cr = s.get('closing_rate', {})
        print(f"\nPhases:  far={ph.get('far_pct')}%  approaching={ph.get('approaching_frames')}  close={ph.get('close_frames')}  intercept={ph.get('intercept_frames')}")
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

        df_ext = self._load_pid_ext(folder)
        df_laps = self.compute_lap_metrics(df_ext)
        if not df_laps.empty:
            lap_cols = [c for c in ['lap_id', 'n_frames', 'escape_rate',
                                    'far_escape_count', 'close_escape_count', 'ev_at_far_escape_mean',
                                    'mean_error_ver', 'mean_cmd_ver',
                                    'mean_cmd_fwd', 'lock_on_frames'] if c in df_laps.columns]
            print(f"\nLaps ({len(df_laps)} total):")
            print(df_laps[lap_cols].to_string(index=False))

        print(f"\nDiagnosis:")
        for finding in self.diagnose(folder):
            print(f"  {finding}")
        print()

    def print_list(self, n_last: Optional[int] = None):
        df = self.list_runs(n_last=n_last)
        cols = ['experiment', 'duration_sec', 'dist_start_m', 'dist_min_m',
                'intercept_complete', 'far_pct', 'error_ver_mean',
                'z_vs_xy_ratio', 'kp_fwd_end', 'closing_rate_last50']
        cols = [c for c in cols if c in df.columns]
        print(df[cols].to_string(index=False))

# ----------------------------------------------------------------------------------------------------------------------
if __name__ == '__main__':
    if len(sys.argv) < 2:
        print('Usage:')
        print('  python utils_experiment_analysis.py <folder_runs>               # summarize latest')
        print('  python utils_experiment_analysis.py <folder_runs> <exp_folder>  # summarize specific')
        print('  python utils_experiment_analysis.py <folder_runs> list [N]      # list last N runs')
        sys.exit(1)

    folder_runs = sys.argv[1]
    A = ExperimentAnalyzer(folder_runs)

    if len(sys.argv) >= 3 and sys.argv[2] == 'list':
        n_last = int(sys.argv[3]) if len(sys.argv) >= 4 else None
        A.print_list(n_last=n_last)
    elif len(sys.argv) >= 3 and sys.argv[2] == 'laps':
        folder = sys.argv[3] if len(sys.argv) >= 4 else None
        df_ext = ExperimentAnalyzer._load_pid_ext(A._resolve(folder))
        df_laps = ExperimentAnalyzer.compute_lap_metrics(df_ext)
        if df_laps.empty:
            print('No lap data found (lap_id column missing or df_PID_ext.csv empty)')
        else:
            print(df_laps.to_string(index=False))
    elif len(sys.argv) >= 3:
        A.print_summary(folder=sys.argv[2])
    else:
        A.print_summary()
