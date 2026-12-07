import numpy
import pandas
# ----------------------------------------------------------------------------------------------------------------------
class MetricsCollector:
    def __init__(self):
        self.axes = []
        return

    # ------------------------------------------------------------------------------------------------------------------
    def calc_metrics_one(self,df, pid_params):
        dt = df['dt'].values.astype(float)
        sq = df['diag_filtered'].values.astype(float)
        dt_clipped  = numpy.clip(dt, 1e-3, 0.05)
        closing     = numpy.diff(sq) / dt_clipped[1:]

        # CVE: only count frames where the distance error is meaningful (the drone is off the follow distance).
        # Without this mask, frames held at the follow distance (size rate≈0) pull the mean to ~0.10
        # even when the frames of coming to it are efficient.
        e_fwd  = df['error_fwd'].values.astype(float)
        tol_fwd = pid_params.PID_tol_fwd
        off_mask = numpy.abs(e_fwd[1:]) > tol_fwd
        if off_mask.sum() > 5:
            scale      = numpy.percentile(numpy.abs(closing[off_mask]), 95) + 1e-9
            cve_global = float(numpy.nanmean(closing[off_mask] / scale))
        else:
            cve_global = float('nan')

        _AXES = [
            ('hor', 'PID_tol_hor', 'PID_kp_hor', 'PID_ki_hor', 'PID_kd_hor', False),
            ('ver', 'PID_tol_ver', 'PID_kp_ver', 'PID_ki_ver', 'PID_kd_ver', False),
            ('fwd', 'PID_tol_fwd', 'PID_kp_fwd', 'PID_ki_fwd', 'PID_kd_fwd', True),
        ]

        self.axes = []
        for axis, tol_a, kp_a, ki_a, kd_a, use_cve in _AXES:
            self.axes.append(self._compute_axis(
                axis=axis,
                error=df[f'error_{axis}'].values,
                cmd=df[f'cmd_{axis}'].values,
                tol=getattr(pid_params, tol_a),
                kp=getattr(pid_params, kp_a),
                ki=getattr(pid_params, ki_a),
                kd=getattr(pid_params, kd_a),
                cve=cve_global if use_cve else None,
            ))

        rows = []
        for a in self.axes:
            row = dict(a)
            row['align'] = round(a['align'], 4) if not numpy.isnan(a['align']) else None
            row['cve']   = round(a['cve'],   4) if not numpy.isnan(a['cve'])   else None
            row['stall_frac'] = round(a['stall_frac'], 4)
            row['mean_err']   = round(a['mean_err'],   4)
            row['std_err']    = round(a['std_err'],    4)
            row['mean_cmd']   = round(a['mean_cmd'],   4)
            row['err_trend']  = round(a['err_trend'],  4)
            row['kp']         = round(a['kp'],         4)
            row['ki']         = round(a['ki'],         4)
            row['kd']         = round(a['kd'],         4)
            rows.append(row)
        df = pandas.DataFrame(rows)

        return df
    # ------------------------------------------------------------------------------------------------------------------
    def _count_crossings(self, signal, min_gap=3):
        signal = numpy.asarray(signal, float)
        if len(signal) < 5:
            return 0
        d = numpy.diff(signal)
        count, last = 0, -min_gap
        for i in range(1, len(d)):
            if d[i - 1] * d[i] < 0 and (i - last) >= min_gap:
                count += 1
                last = i
        return count

    # ------------------------------------------------------------------------------------------------------------------
    def _settling_times(self, e, tol, hold_n=10, min_gap=5):
        crossings, last = [], -(10 ** 9)
        for i in range(1, len(e)):
            if e[i - 1] * e[i] < 0 and (i - last) >= min_gap:
                crossings.append(i)
                last = i
        inside = numpy.abs(e) <= tol
        settle_frames = []
        for i0 in crossings:
            found = False
            for i1 in range(i0, len(e) - hold_n):
                if inside[i1:i1 + hold_n].all():
                    settle_frames.append(i1 - i0)
                    found = True
                    break
            if not found:
                settle_frames.append(numpy.nan)
        return crossings, settle_frames

    # ------------------------------------------------------------------------------------------------------------------
    def _compute_axis(self, axis, error, cmd, tol, kp, ki, kd, cve=None):
        e = numpy.asarray(error, float)
        c = numpy.asarray(cmd,   float)

        mean_err  = float(numpy.mean(numpy.abs(e)))
        std_err   = float(numpy.std(e))
        mean_cmd  = float(numpy.mean(numpy.abs(c)))
        osc       = self._count_crossings(e, min_gap=3)

        # err_trend: mean abs-error in last quarter minus first quarter of the window.
        # Positive → error growing (target pulling away). Negative → converging.
        q = max(1, len(e) // 4)
        err_trend = float(numpy.mean(numpy.abs(e[-q:])) - numpy.mean(numpy.abs(e[:q])))

        if numpy.std(c) < 1e-9 or numpy.std(e) < 1e-9:
            align = float('nan')
        else:
            align = float(numpy.corrcoef(c, e)[0, 1])

        stall_frac = float(((numpy.abs(e) > tol) & (numpy.abs(c) < tol * 0.5)).mean())

        crossings_idx, sf = self._settling_times(e, tol)
        crossings_count   = len(crossings_idx)
        median_sf         = numpy.nanmedian(sf) if sf else numpy.nan
        settle_frames     = int(median_sf) if numpy.isfinite(median_sf) else None

        cve_val = float(cve) if cve is not None else float('nan')

        return {
            'axis':           axis,
            'osc':            osc,
            'align':          align,
            'stall_frac':     stall_frac,
            'mean_err':       mean_err,
            'std_err':        std_err,
            'mean_cmd':       mean_cmd,
            'cve':            cve_val,
            'err_trend':      err_trend,
            'crossings':      crossings_count,
            'settle_frames':  settle_frames,
            'tol':            tol,
            'kp':             kp,
            'ki':             ki,
            'kd':             kd,
        }

    # ------------------------------------------------------------------------------------------------------------------
