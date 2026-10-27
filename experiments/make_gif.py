#!/usr/bin/env python3
"""Render media/sim_nav2.gif from a recorded nav_traj.csv session (true vs believed path). SIMULATION."""
import csv, os, sys
import numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
cfgs = sys.argv[1:] or ['naive', 'inferred']
T = list(csv.reader(open(os.path.join(ROOT, 'experiments/results/nav_traj.csv'))))
G = list(csv.DictReader(open(os.path.join(ROOT, 'experiments/results/nav_trials.csv'))))
img = plt.imread(os.path.join(ROOT, 'src/uno_nav2_description/maps/room.pgm'))
ext = [-0.2, -0.2 + img.shape[1] * 0.05, -0.2, -0.2 + img.shape[0] * 0.05]
data = {c: np.array([[float(v) for v in r[3:]] for r in T if r[0] == c and r[1] == '0']) for c in cfgs}
goals = {c: [(float(g['goal_x']), float(g['goal_y'])) for g in G if g['config'] == c and g['session'] == '0'] for c in cfgs}
n = max(len(d) for d in data.values()); step = 3; frames = range(0, n, step)
fig, axs = plt.subplots(1, len(cfgs), figsize=(5.2 * len(cfgs), 4.6))
axs = np.atleast_1d(axs); arts = []
for a, c in zip(axs, cfgs):
    a.imshow(img, cmap='gray', extent=ext, vmin=0, vmax=255 if img.max() > 1 else 1)
    for i, (x, y) in enumerate(goals[c]): a.plot(x, y, 'y*', ms=12, mec='k'); a.text(x + .08, y + .08, str(i + 1), fontsize=8)
    lt, = a.plot([], [], '-', c='#0a5235', lw=2, label='true (Gazebo)'); lb, = a.plot([], [], '--', c='#c0392b', lw=1.5, label='robot believes')
    pt, = a.plot([], [], 'o', c='#0a5235'); pb, = a.plot([], [], 'o', mfc='none', c='#c0392b')
    a.set_title({'naive': 'direction-less encoders, no fix', 'inferred': 'PWM-sign inference + EKF', 'ideal': 'ideal encoders',
                 'inferred_imu': 'inference + EKF + gyro'}.get(c, c), fontsize=10)
    a.legend(loc='upper right', fontsize=7); a.set_xticks([]); a.set_yticks([])
    a.text(0.01, 0.01, 'SIMULATION', transform=a.transAxes, color='#a00', fontsize=8)
    arts.append((data[c], lt, lb, pt, pb))
fig.tight_layout()

def upd(k):
    out = []
    for d, lt, lb, pt, pb in arts:
        j = min(k, len(d) - 1)
        lt.set_data(d[:j, 1], d[:j, 2]); lb.set_data(d[:j, 4], d[:j, 5])
        pt.set_data([d[j, 1]], [d[j, 2]]); pb.set_data([d[j, 4]], [d[j, 5]]); out += [lt, lb, pt, pb]
    return out
FuncAnimation(fig, upd, frames=frames, blit=True).save(os.path.join(ROOT, 'media/sim_nav2.gif'), writer=PillowWriter(fps=12), dpi=70)
print('wrote media/sim_nav2.gif', len(frames), 'frames')
