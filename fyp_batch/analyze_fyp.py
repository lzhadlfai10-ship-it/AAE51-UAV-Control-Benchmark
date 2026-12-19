# -*- coding: utf-8 -*-
"""
FYP AAE51 batch analysis (real high-rate CSVs from fyp_flight.py).

Reads per-run CSVs (20 columns), keeps steady task segments, computes:
  - altitude z RMSE/MAE/bias/SD, horizontal error
  - control correction activity and control-law compute time
  - per-run table and mean +/- SD across repetitions (n=3)
  - English-label figures for the interim report.

No synthetic data: every number comes from the CSV rows. Smoke runs
(id contains 'rsmoke') are excluded by default.

Usage:
  python analyze_fyp.py <csv_dir> [out_dir]
"""
import csv
import math
import os
import sys
import statistics as st

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

CONFIG_ORDER = [
    ('pid', '', 'PID'),
    ('dob', '', 'DOB'),
    ('smc', 'sign', 'SMC-sign'),
    ('smc', 'sat', 'SMC-sat'),
    ('smc', 'tanh', 'SMC-tanh'),
    ('stsmc', '', 'STSMC'),
    ('mpc', '', 'MPC'),
]
LABEL = {(c, s): lab for c, s, lab in CONFIG_ORDER}


def fnum(x):
    try:
        if x is None or x == '':
            return None
        v = float(x)
        if math.isnan(v) or math.isinf(v):
            return None
        return v
    except Exception:
        return None


def rmse(vals):
    return math.sqrt(sum(v * v for v in vals) / len(vals)) if vals else float('nan')


def steady_rows(rows, task):
    """Select the measured task segment and drop entry/exit transients."""
    if task == 'height':
        seg = [r for r in rows if r['phase'] == 'hover']
        if not seg:
            return []
        t = [fnum(r['t']) for r in seg]
        t0, t1 = min(t), max(t)
        lo, hi = t0 + 5.0, t1 - 3.0
        out = [r for r in seg if (fnum(r['t']) is not None and lo <= fnum(r['t']) <= hi)]
        return out or seg
    # square / circle / eight: phase equals task name; drop first 8 s and last 3 s
    seg = [r for r in rows if r['phase'] == task]
    if not seg:
        return []
    t = [fnum(r['t']) for r in seg if fnum(r['t']) is not None]
    if not t:
        return seg
    lo, hi = min(t) + 8.0, max(t) - 3.0
    out = [r for r in seg if (fnum(r['t']) is not None and lo <= fnum(r['t']) <= hi)]
    return out or seg


def analyze_file(path):
    with open(path, newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return None
    run_id = rows[0].get('run_id', os.path.basename(path))
    if 'rsmoke' in run_id:
        return None
    ctrl = rows[0].get('ctrl', '')
    switch = rows[0].get('switch', '') or ''
    task = run_id.split('_')[0]
    seg = steady_rows(rows, task)
    if len(seg) < 10:
        return None

    ez, exy, corr, calc = [], [], [], []
    prev_corr = None
    corr_step = []
    dhat, wint = [], []
    mpc_calls = None
    ts = []
    for r in seg:
        v = fnum(r.get('err_z'))
        if v is not None:
            ez.append(v)
        h = fnum(r.get('err_xy'))
        if h is not None:
            exy.append(h)
        c = fnum(r.get('corr'))
        if c is not None:
            corr.append(c)
            if prev_corr is not None:
                corr_step.append(abs(c - prev_corr))
            prev_corr = c
        ms = fnum(r.get('calc_ms'))
        if ms is not None:
            calc.append(ms)
        d = fnum(r.get('d_hat'))
        if d is not None:
            dhat.append(d)
        w = fnum(r.get('w_int'))
        if w is not None:
            wint.append(w)
        mc = fnum(r.get('mpc_calls'))
        if mc is not None:
            mpc_calls = mc
        tt = fnum(r.get('t'))
        if tt is not None:
            ts.append(tt)

    dt_med = float('nan')
    if len(ts) > 2:
        dts = [b - a for a, b in zip(ts, ts[1:]) if b > a]
        if dts:
            dt_med = st.median(dts)

    res = {
        'run_id': run_id,
        'task': task,
        'ctrl': ctrl,
        'switch': switch,
        'config': LABEL.get((ctrl, switch), (ctrl + ('-' + switch if switch else ''))),
        'n_rows_seg': len(seg),
        'dt_median_s': round(dt_med, 4),
        'rmse_z': rmse(ez),
        'mae_z': (sum(abs(v) for v in ez) / len(ez)) if ez else float('nan'),
        'bias_z': (sum(ez) / len(ez)) if ez else float('nan'),
        'sd_err_z': st.pstdev(ez) if len(ez) > 1 else 0.0,
        'rmse_xy': rmse(exy),
        'corr_rms': rmse(corr),
        'corr_max_step': max(corr_step) if corr_step else float('nan'),
        'calc_mean_ms': (sum(calc) / len(calc)) if calc else float('nan'),
        'calc_p95_ms': (sorted(calc)[int(0.95 * (len(calc) - 1))]) if calc else float('nan'),
        'dhat_rms': rmse(dhat) if dhat else '',
        'w_rms': rmse(wint) if wint else '',
        'mpc_calls': mpc_calls if mpc_calls is not None else '',
    }
    return res


def write_csv(path, fieldnames, records):
    with open(path, 'w', newline='', encoding='utf-8-sig') as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in records:
            w.writerow(r)


def mean_sd(vals):
    vals = [v for v in vals if isinstance(v, (int, float)) and not math.isnan(v)]
    if not vals:
        return float('nan'), float('nan'), 0
    m = sum(vals) / len(vals)
    sd = st.stdev(vals) if len(vals) > 1 else 0.0
    return m, sd, len(vals)


def grouped(per_run, task):
    groups = {}
    for r in per_run:
        if r['task'] != task:
            continue
        groups.setdefault(r['config'], []).append(r)
    # order by CONFIG_ORDER
    order = [lab for _, _, lab in CONFIG_ORDER]
    keys = [k for k in order if k in groups] + [k for k in groups if k not in order]
    return keys, groups


def bar_mean_sd(keys, groups, metric, ylabel, title, outpath, rotate=20):
    means, sds = [], []
    for k in keys:
        m, s, _ = mean_sd([r[metric] for r in groups[k]])
        means.append(m); sds.append(s)
    fig, ax = plt.subplots(figsize=(7.2, 4.0), dpi=200)
    xs = range(len(keys))
    ax.bar(xs, means, yerr=sds, capsize=4, color='#4C78A8',
           edgecolor='black', linewidth=0.6, error_kw={'lw': 1.0})
    ax.set_xticks(list(xs))
    ax.set_xticklabels(keys, rotation=rotate, ha='right')
    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.grid(axis='y', alpha=0.3)
    fig.tight_layout()
    fig.savefig(outpath)
    plt.close(fig)


def timeseries_grid(csv_dir, task, outpath):
    """One representative run (first) per config: z error vs segment time."""
    fig, axes = plt.subplots(2, 4, figsize=(13, 5.2), dpi=200, sharex=False)
    axes = axes.ravel()
    used = 0
    for ci, (c, sw, lab) in enumerate(CONFIG_ORDER):
        ax = axes[ci]
        match = None
        for fn in sorted(os.listdir(csv_dir)):
            if not fn.endswith('.csv') or 'rsmoke' in fn:
                continue
            if not fn.startswith(task + '_' + c):
                continue
            if sw and (('_' + sw + '_') not in fn):
                continue
            if (not sw) and c == 'smc':
                continue
            match = os.path.join(csv_dir, fn)
            break
        if match is None:
            ax.set_visible(False)
            continue
        with open(match, newline='', encoding='utf-8') as f:
            rows = list(csv.DictReader(f))
        seg = steady_rows(rows, task)
        tt, ez = [], []
        tbase = None
        for r in seg:
            t = fnum(r['t']); e = fnum(r['err_z'])
            if t is None or e is None:
                continue
            if tbase is None:
                tbase = t
            tt.append(t - tbase); ez.append(e)
        ax.plot(tt, ez, lw=0.9, color='#E45756')
        ax.axhline(0, color='k', lw=0.6)
        ax.set_title(lab, fontsize=9)
        ax.grid(alpha=0.3)
        if ci >= 4:
            ax.set_xlabel('Time in steady segment (s)')
        if ci % 4 == 0:
            ax.set_ylabel('z error (m)')
        used += 1
    for j in range(used, len(axes)):
        axes[j].set_visible(False)
    fig.suptitle('Altitude tracking error (representative run, steady segment): ' + task)
    fig.tight_layout()
    fig.savefig(outpath)
    plt.close(fig)


def xy_trajectory(csv_dir, outpath):
    fig, ax = plt.subplots(figsize=(5.6, 5.2), dpi=200)
    colors = plt.cm.tab10.colors
    for ci, (c, sw, lab) in enumerate(CONFIG_ORDER):
        match = None
        for fn in sorted(os.listdir(csv_dir)):
            if fn.endswith('.csv') and 'square' in fn and c in fn and 'rsmoke' not in fn:
                if sw and ('_' + sw + '_') not in fn:
                    continue
                if (not sw) and c == 'smc':
                    continue
                match = os.path.join(csv_dir, fn)
                break
        if match is None:
            continue
        with open(match, newline='', encoding='utf-8') as f:
            rows = list(csv.DictReader(f))
        seg = [r for r in rows if r['phase'] == 'square']
        xs = [fnum(r['x']) for r in seg]; ys = [fnum(r['y']) for r in seg]
        xs = [v for v in xs if v is not None]; ys = [v for v in ys if v is not None]
        if xs:
            ax.plot(xs, ys, lw=0.9, color=colors[ci % 10], label=lab, alpha=0.85)
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    ax.set_title('Horizontal trajectory, square task (representative run)')
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig(outpath)
    plt.close(fig)


def main():
    csv_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), 'fyp_data')
    out_dir = sys.argv[2] if len(sys.argv) > 2 else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), 'analysis_out')
    os.makedirs(out_dir, exist_ok=True)

    per_run = []
    for fn in sorted(os.listdir(csv_dir)):
        if fn.endswith('.csv'):
            try:
                r = analyze_file(os.path.join(csv_dir, fn))
                if r:
                    per_run.append(r)
            except Exception as e:
                print('SKIP', fn, repr(e))

    if not per_run:
        print('NO VALID RUNS in', csv_dir)
        return

    fields = list(per_run[0].keys())
    write_csv(os.path.join(out_dir, 'per_run_metrics.csv'), fields, per_run)

    summary = []
    for task in ('height', 'square'):
        keys, groups = grouped(per_run, task)
        for k in keys:
            row = {'task': task, 'config': k, 'n': len(groups[k])}
            for metric, name in [('rmse_z', 'rmse_z'), ('mae_z', 'mae_z'),
                                 ('bias_z', 'bias_z'), ('sd_err_z', 'sd_z'),
                                 ('rmse_xy', 'rmse_xy'), ('corr_rms', 'corr_rms'),
                                 ('corr_max_step', 'corr_max_step'),
                                 ('calc_mean_ms', 'calc_mean_ms'),
                                 ('calc_p95_ms', 'calc_p95_ms')]:
                m, s, n = mean_sd([r[metric] for r in groups[k]])
                row[name + '_mean'] = round(m, 5)
                row[name + '_sd'] = round(s, 5)
            summary.append(row)

    sfields = ['task', 'config', 'n']
    for name in ['rmse_z', 'mae_z', 'bias_z', 'sd_z', 'rmse_xy', 'corr_rms',
                 'corr_max_step', 'calc_mean_ms', 'calc_p95_ms']:
        sfields += [name + '_mean', name + '_sd']
    write_csv(os.path.join(out_dir, 'summary_by_config.csv'), sfields, summary)

    for task in ('height', 'square'):
        keys, groups = grouped(per_run, task)
        if not keys:
            continue
        bar_mean_sd(keys, groups, 'rmse_z', 'Altitude RMSE (m)',
                     'Altitude RMSE by controller, ' + task + ' (mean +/- SD)',
                     os.path.join(out_dir, 'fig_%s_rmse_z.png' % task))
        bar_mean_sd(keys, groups, 'corr_rms', 'RMS setpoint correction (m)',
                     'Control activity by controller, ' + task,
                     os.path.join(out_dir, 'fig_%s_activity.png' % task))
        bar_mean_sd(keys, groups, 'calc_mean_ms', 'Control law time (ms)',
                     'Average control-law computation time, ' + task,
                     os.path.join(out_dir, 'fig_%s_calc.png' % task))
        if task == 'square':
            bar_mean_sd(keys, groups, 'rmse_xy', 'Horizontal RMSE (m)',
                         'Horizontal RMSE by controller, square (PX4 horizontal loop)',
                         os.path.join(out_dir, 'fig_square_rmse_xy.png'))
        try:
            timeseries_grid(csv_dir, task,
                            os.path.join(out_dir, 'fig_%s_error_grid.png' % task))
        except Exception as e:
            print('timeseries failed', task, repr(e))

    try:
        xy_trajectory(csv_dir, os.path.join(out_dir, 'fig_square_xy.png'))
    except Exception as e:
        print('xy trajectory failed', repr(e))

    print('RUNS_ANALYZED=', len(per_run))
    print('OUT=', out_dir)
    for r in summary:
        print(r['task'], r['config'], 'n=%d' % r['n'],
              'rmse_z=%.4f±%.4f' % (r['rmse_z_mean'], r['rmse_z_sd']),
              'xy=%.4f' % r['rmse_xy_mean'],
              'corr=%.4f' % r['corr_rms_mean'],
              'calc=%.3fms' % r['calc_mean_ms_mean'])


if __name__ == '__main__':
    main()
