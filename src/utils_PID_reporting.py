import numpy
import pandas as pd
# ----------------------------------------------------------------------------------------------------------------------
import tools_plot_v2
import tools_draw_numpy
# ----------------------------------------------------------------------------------------------------------------------
_OSC_HI             = 2     # crossings per window  → need_damping (lowered to notice slow drone oscillations)
_ESCAPE_ABS         = 2.5   # mean_err > tol * this → need_prevent_escape (large flat error near edge)
_CVE_DECLINE        = 0.01  # meaningful CVE drop between windows
_CENTERING_MISALIGN = 0.15  # centering radius > this → target too off-axis to fly forward
_ANALYSIS_WINDOW    = 150   # rows: classify state from recent history only (prevents dilution)
_CONV_WINDOWS       = 30    # consecutive tuner windows required to declare convergence (~30 s at 1 window/s)
_CONV_CV_MAX        = 0.05  # max coefficient of variation in pct_ok over those windows
# ----------------------------------------------------------------------------------------------------------------------
class PID_Report():
    def __init__(self, config, pid_params):
        self.cve_prev = float('nan')
        self.config = config
        self.pid_params = pid_params
        self.Plotter = tools_plot_v2.Plotter(self.config.folder_out)
        for e in ['error_hor', 'error_ver', 'error_fwd']: self.Plotter.set_color(e, self.Plotter.color_dark_red)
        for e in ['integral_ver','integral_hor']: self.Plotter.set_color(e, self.Plotter.color_marsala)
        for e in ['brake_fwd','gain_fwd']: self.Plotter.set_color(e, self.Plotter.color_grass)
        for e in ['d_error_hor', 'd_error_ver', 'd_error_fwd']: self.Plotter.set_color(e, self.Plotter.color_gray)
        for e in ['cmd_hor','cmd_ver','cmd_fwd']: self.Plotter.set_color(e, self.Plotter.color_green)
        for e in ['tol_hor_p', 'tol_ver_p', 'tol_fwd_p']: self.Plotter.set_color(e, self.Plotter.color_light_gray)
        for e in ['tol_hor_n', 'tol_ver_n', 'tol_fwd_n']: self.Plotter.set_color(e, self.Plotter.color_light_gray)
        return

    # ------------------------------------------------------------------------------------------------------------------
    def classify_state(self, osc, err_trend, mean_err, tol, axis):
        osc_th = 2 if axis in ('ver', 'fwd') else 4
        if osc >= osc_th:                                                  return 'need_damping'
        if axis != 'fwd' and mean_err > tol * _ESCAPE_ABS:                 return 'need_prevent_escape'  # large flat error near edge
        if axis != 'fwd' and mean_err > tol and err_trend > tol * 0.5:     return 'need_prevent_escape'  # meaningful growth while off-tolerance
        if mean_err > tol:                                                  return 'need_gain'
        return 'ok'

    # ------------------------------------------------------------------------------------------------------------------
    def _count_crossings(self, error, min_gap=5):
        count, last = 0, -(10 ** 9)
        for i in range(1, len(error)):
            if error[i - 1] * error[i] < 0 and (i - last) >= min_gap:
                count += 1
                last = i
        return count

    # ------------------------------------------------------------------------------------------------------------------
    def _cve(self, dt, diag):
        dt = numpy.clip(dt, 1e-3, 0.05)
        closing = numpy.diff(diag) / dt[1:]
        scale = numpy.nanpercentile(numpy.abs(closing), 95) + 1e-9
        return closing / scale

    # ------------------------------------------------------------------------------------------------------------------
    def cmd_saturation_ratio(self, cmd, max_d, dt):
        d_cmd = numpy.abs(numpy.diff(cmd))
        limit = max_d * dt[1:]
        if len(d_cmd) == 0:
            return 0.0
        return float(numpy.mean(d_cmd > limit * 0.95))

    # ------------------------------------------------------------------------------------------------------------------
    def scale(self, y, bias, scale_factor):
        return y * scale_factor + bias

    # ------------------------------------------------------------------------------------------------------------------
    def enrich_logs(self, df):
        if df is None or df.shape[0] < 10:
            return pd.DataFrame([])

        df = df.copy()
        dt = df['dt'].values.astype(float)

        cve_vals = self._cve(dt, df['diag_filtered'].values.astype(float))
        cve_mean = float(numpy.nanmean(cve_vals))
        cve_declining = (not numpy.isnan(cve_mean) and not numpy.isnan(self.cve_prev) and (cve_mean - self.cve_prev) < -_CVE_DECLINE)
        self.cve_prev    = cve_mean
        df['cve_mean']      = numpy.concatenate([[numpy.nan], cve_vals])
        df['cve_declining'] = cve_declining


        df['err_3d'] = numpy.sqrt(df['error_hor'].values.astype(float) ** 2 + df['error_ver'].values.astype(float) ** 2 + df['error_fwd'].values.astype(float) ** 2)

        centering_mean = float(numpy.nanmean(numpy.sqrt(df['error_hor'].values.astype(float) ** 2 +df['error_ver'].values.astype(float) ** 2)))
        df['centering_misaligned'] = centering_mean > _CENTERING_MISALIGN


        df_recent = df.iloc[-_ANALYSIS_WINDOW:]
        # state classification must use only tracking frames — escape frames have NaN errors
        df_recent_track = df_recent[df_recent['is_escape'] == 0] if 'is_escape' in df_recent.columns else df_recent

        for err_col, cmd_col, tol_attr, max_d_attr, suffix in [
            ('error_hor', 'cmd_hor', 'PID_tol_hor', 'max_d_hor', 'hor'),
            ('error_ver', 'cmd_ver', 'PID_tol_ver', 'max_d_ver', 'ver'),
            ('error_fwd', 'cmd_fwd', 'PID_tol_fwd', 'max_d_fwd', 'fwd'),
        ]:
            tol   = getattr(self.pid_params, tol_attr)

            if df_recent_track.empty:
                # all recent frames are escapes — do_tune 'escape' state triggers no kp changes
                df['err_trend_' + suffix] = float('nan')
                df['mean_err_'  + suffix] = float('nan')
                df['state_'     + suffix] = 'escape'
                continue

            error = df_recent_track[err_col].values.astype(float)
            osc       = self._count_crossings(error)
            q         = max(1, len(error) // 4)
            err_trend = float(numpy.mean(numpy.abs(error[-q:])) - numpy.mean(numpy.abs(error[:q])))
            mean_err  = float(numpy.mean(numpy.abs(error)))

            df['err_trend_' + suffix] = err_trend
            df['mean_err_'  + suffix] = mean_err
            df['state_'     + suffix] = self.classify_state(osc, err_trend, mean_err, tol, suffix)

        return df

    # ------------------------------------------------------------------------------------------------------------------
    def panel(self, df, H, W, column_name, bias, sf):
        n_prev = W
        clr_bg = (226, 230, 231)
        im = numpy.full((H, W, 3), clr_bg, dtype=numpy.uint8)
        if df is None or df.empty:return im
        values = df[column_name].iloc[-n_prev:].values[::-1]
        if numpy.percentile(numpy.abs(values), 95) in range(-1, 2):
            values_scaled = self.scale(values, bias, sf)
        else:
            values_scaled = self.scale(values / (numpy.percentile(numpy.abs(values), 95) + 1e-9), bias, sf)

        pts = [(W - i, int(numpy.clip(H - sv, 0, H - 1)))for i, (rv, sv) in enumerate(zip(values, values_scaled)) if not numpy.isnan(rv) and not numpy.isnan(sv)]
        im = tools_draw_numpy.draw_points_fast(im, pts, color=(0, 0, 0), w=1)
        cur = values[0] if len(values) and not numpy.isnan(values[0]) else float('nan')
        im = tools_draw_numpy.draw_text_super_fast(im, '%s %.2f' % (column_name, cur), (4, 8), color_fg=(0, 0, 0), font_size=12)
        return im
    # ------------------------------------------------------------------------------------------------------------------
    def draw_logs_reach(self, image, df):

        H,W     = image.shape[0],200
        bar   = numpy.full((H, 1, 3), 64, dtype=numpy.uint8)
        image_res = image

        for col in ['err_3d', 'target_distance_m']:
            image_res = numpy.concatenate([image_res, bar, self.panel(df,H, W,col, H / 2, H / 2)], axis=1)

        return image_res
    # ------------------------------------------------------------------------------------------------------------------
