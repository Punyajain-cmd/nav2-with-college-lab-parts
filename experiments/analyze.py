#!/usr/bin/env python3
"""Summarise SIMULATION results -> experiments/results/summary.csv + experiments/plots/*.png (+ media/sim_nav2.gif).
Only reads CSVs written by umbmark / nav_trials / UnoSystem latency log; nothing is hand-entered."""
import csv, json, os, sys
from collections import defaultdict
import numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
R, P, M = (os.path.join(ROOT, d) for d in ('experiments/results', 'experiments/plots', 'media'))
os.makedirs(P, exist_ok=True); os.makedirs(M, exist_ok=True)
ORDER = ['ideal', 'naive', 'inferred_v1', 'inferred_noekf', 'inferred', 'inferred_imu']
LABEL = {'ideal': 'ideal encoders\n(signed, 4096/rev)', 'naive': 'direction-less\n20 slots, no fix',
         'inferred': 'PWM-sign v2 (lag model)\n+ EKF', 'inferred_v1': 'PWM-sign v1 (dead-time)\n+ EKF', 'inferred_noekf': 'PWM-sign inference\n(no EKF)', 'inferred_imu': 'inference + EKF\n+ optional gyro'}
COL = {'inferred_v1': '#e67e22', 'inferred_noekf': '#27ae60', 'ideal': '#555555', 'naive': '#c0392b', 'inferred': '#0a5235', 'inferred_imu': '#2e86c1'}
TAG = 'SIMULATION (Gazebo twin + Uno emulator)'


def rows(name):
    f = os.path.join(R, name)
    return list(csv.DictReader(open(f))) if os.path.exists(f) else []


def stamp(ax):
    ax.text(0.99, 0.01, TAG, transform=ax.transAxes, ha='right', va='bottom', fontsize=8, color='#a00', alpha=0.8)


summary = {}
umb, nav, lat = rows('umbmark.csv'), rows('nav_trials.csv'), rows('latency_emulator.csv')
# Runs during which the whole machine froze (odom stream gap > 1 s: VM/container suspended, every process stopped
# in wall time) are not robot behaviour; they are excluded and counted. This freeze is what produced v1's 23.5 m EKF
# "divergence" (the EKF dead-reckons its last velocity across the gap).
STALL = 1.0
stalled = lambda r: float(r.get('odom_max_gap_s') or 0) > STALL or r.get('single_publisher', '1') != '1'
summary['excluded_stalled_runs'] = {'umbmark': sum(map(stalled, umb)), 'nav': sum(map(stalled, nav)), 'stall_threshold_s': STALL}
umb, nav = [r for r in umb if not stalled(r)], [r for r in nav if not stalled(r)]
cfgs = [c for c in ORDER if any(r['config'] == c for r in umb + nav)]

# ---- UMBmark ----
if umb:
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.6))
    for c in cfgs:
        rr = [r for r in umb if r['config'] == c]
        if not rr: continue
        for d, mk in (('CW', 'o'), ('CCW', 's')):
            q = [r for r in rr if r['direction'] == d]
            a1.scatter([float(r['odom_ex_m']) for r in q], [float(r['odom_ey_m']) for r in q], marker=mk, color=COL[c],
                       label=f"{c} {d}", alpha=0.8)
        oe = np.array([float(r['odom_err_m']) for r in rr])
        cg = {}
        for d in ('CW', 'CCW'):
            q = [r for r in rr if r['direction'] == d and r['completed'] == '1']   # UMBmark: completed squares only
            if not q: continue
            cg[d] = np.hypot(np.mean([float(r['odom_ex_m']) for r in q]), np.mean([float(r['odom_ey_m']) for r in q]))
        summary[f'umbmark_{c}'] = dict(n=len(rr), completed=sum(int(r['completed']) for r in rr),
                                      odom_err_mean_m=round(float(oe.mean()), 3), odom_err_max_m=round(float(oe.max()), 3),
                                      emax_m=round(float(max(cg.values())), 3) if cg else None,
                                      odom_err_median_m=round(float(np.median(oe)), 3),
                                      single_publisher_all=all(r.get('single_publisher', '1') == '1' for r in rr),
                                      odom_max_gap_s=round(max(float(r.get('odom_max_gap_s') or 0) for r in rr), 3))
    a1.axhline(0, c='k', lw=.5); a1.axvline(0, c='k', lw=.5); a1.set_aspect('equal', 'datalim')
    a1.set_xlabel('odometry error x [m]'); a1.set_ylabel('odometry error y [m]'); a1.set_title('UMBmark 1 m square: true − odometry end point')
    a1.legend(fontsize=7, ncol=2); stamp(a1)
    ks = [c for c in cfgs if summary.get(f'umbmark_{c}', {}).get('emax_m') is not None]
    a2.bar(range(len(ks)), [summary[f'umbmark_{c}']['emax_m'] for c in ks], color=[COL[c] for c in ks])
    a2.set_xticks(range(len(ks))); a2.set_xticklabels([LABEL[c] for c in ks], fontsize=8)
    a2.set_ylabel('E_max,syst [m] (UMBmark)'); a2.set_yscale('log'); a2.set_title('Systematic odometry error (lower is better)')
    for i, c in enumerate(ks): a2.text(i, summary[f'umbmark_{c}']['emax_m'], f"{summary[f'umbmark_{c}']['emax_m']:.3f}", ha='center', va='bottom', fontsize=9)
    stamp(a2); fig.tight_layout(); fig.savefig(os.path.join(P, 'umbmark.png'), dpi=150); plt.close(fig)

# ---- Nav2 trials ----
if nav:
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.4))
    ks = [c for c in cfgs if any(r['config'] == c for r in nav)]
    for c in ks:
        rr = [r for r in nav if r['config'] == c]
        s = np.array([int(r['success']) for r in rr]); t = np.array([float(r['time_s']) for r in rr])
        te = np.array([float(r['true_err_m']) for r in rr]); dr = np.array([float(r['drift_m']) for r in rr])
        nsucc = np.array([r['nav2_status'] == 'SUCCEEDED' for r in rr])
        summary[f'nav_{c}'] = dict(n=len(rr), success=int(s.sum()), success_rate=round(float(s.mean()), 3),
                                   nav2_reported_success=int(nsucc.sum()),
                                   time_to_goal_median_s=round(float(np.median(t[s == 1])), 1) if s.any() else None,
                                   true_err_median_m=round(float(np.median(te)), 3), drift_median_m=round(float(np.median(dr)), 3),
                                   drift_max_m=round(float(dr.max()), 3),
                                   single_publisher_all=all(r.get('single_publisher', '1') == '1' for r in rr))
    x = range(len(ks))
    axs[0].bar(x, [100 * summary[f'nav_{c}']['success_rate'] for c in ks], color=[COL[c] for c in ks])
    for i, c in enumerate(ks): axs[0].text(i, 100 * summary[f'nav_{c}']['success_rate'] + 1, f"{summary[f'nav_{c}']['success']}/{summary[f'nav_{c}']['n']}", ha='center', fontsize=9)
    axs[0].set_ylim(0, 110); axs[0].set_ylabel('goal success [%]\n(Nav2 SUCCEEDED and true error < 0.25 m)')
    axs[1].boxplot([[float(r['true_err_m']) for r in nav if r['config'] == c] for c in ks], positions=list(x))
    axs[1].set_ylabel('true distance to goal at end [m]'); axs[1].axhline(0.25, ls='--', c='k', lw=.8)
    axs[2].boxplot([[float(r['time_s']) for r in nav if r['config'] == c and r['success'] == '1'] or [np.nan] for c in ks], positions=list(x))
    axs[2].set_ylabel('time-to-goal, successful trials [s]')
    for a in axs: a.set_xticks(list(x)); a.set_xticklabels([LABEL[c] for c in ks], fontsize=7); stamp(a)
    fig.suptitle('Nav2 goal trials, 4 sessions x 5 goals per config (odometry-only localisation)'); fig.tight_layout()
    fig.savefig(os.path.join(P, 'nav_trials.png'), dpi=150); plt.close(fig)
    # drift vs trial index within a session
    fig, a = plt.subplots(figsize=(6.5, 4.2))
    for c in ks:
        rr = [r for r in nav if r['config'] == c]
        idx = sorted(set(int(r['trial']) for r in rr))
        a.plot(idx, [np.median([float(r['drift_m']) for r in rr if int(r['trial']) == i]) for i in idx], 'o-', color=COL[c], label=LABEL[c].replace('\n', ' '))
    a.set_xlabel('goal # within session (no relocalisation)'); a.set_ylabel('median |true − believed| [m]'); a.set_yscale('log')
    a.legend(fontsize=7); a.set_title('Localisation drift accumulates per goal'); stamp(a); fig.tight_layout()
    fig.savefig(os.path.join(P, 'nav_drift.png'), dpi=150); plt.close(fig)

# ---- serial latency ----
if lat:
    rtt = np.array([float(r['rtt_ms']) for r in lat])
    summary['serial_rtt_emulator'] = dict(n=int(len(rtt)), mean_ms=round(float(rtt.mean()), 2), p50_ms=round(float(np.percentile(rtt, 50)), 2),
                                          p95_ms=round(float(np.percentile(rtt, 95)), 2), p99_ms=round(float(np.percentile(rtt, 99)), 2),
                                          max_ms=round(float(rtt.max()), 2))
    fig, a = plt.subplots(figsize=(6.5, 4))
    a.hist(rtt, bins=60, color='#0a5235'); a.set_xlabel('V->E round-trip [ms] (115200 baud, emulated byte time)'); a.set_ylabel('count')
    a.set_title(f"Serial RTT in UnoSystem vs pty emulator, n={len(rtt)}"); a.axvline(20, ls='--', c='k', lw=.8); a.text(20, a.get_ylim()[1] * .9, ' 50 Hz budget', fontsize=8)
    stamp(a); fig.tight_layout(); fig.savefig(os.path.join(P, 'serial_latency.png'), dpi=150); plt.close(fig)

with open(os.path.join(R, 'summary.json'), 'w') as f: json.dump(summary, f, indent=1)
with open(os.path.join(R, 'summary.csv'), 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['metric_group', 'key', 'value'])
    for k, v in summary.items():
        for kk, vv in v.items(): w.writerow([k, kk, vv])
print(json.dumps(summary, indent=1))
