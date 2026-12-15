"""Fig: task layout, to scale, with every trial's gripper-tip path (real tip, forward kinematics)."""
import pickle, numpy as np, pandas as pd
from figstyle import *
from matplotlib.patches import Circle, Rectangle
paths = pickle.load(open('paths.pkl', 'rb'))
G = pd.read_csv('grasp_release_positions.csv')
gx, gy, gz = G.gx.median() * 100, G.gy.median() * 100, G.gz.median() * 100
rx, ry, rz = G.rx.median() * 100, G.ry.median() * 100, G.rz.median() * 100
TRAY = TRAY_Z * 100
fig, (a, b) = plt.subplots(1, 2, figsize=(TEXTW, 2.95), gridspec_kw=dict(width_ratios=[1, 1], wspace=0.22))
PATHC = '#b9c9dd'
# ---------------- (a) top view: horizontal = y (arm's left to the left), vertical = x (away from the base)
for v in paths.values():
    P = v['xyz'] * 100; m = v['engaged'] == 1
    a.plot(np.where(m, P[:, 1], np.nan), np.where(m, P[:, 0], np.nan), color=PATHC, lw=0.3, alpha=0.5, zorder=1, rasterized=True)
names = {'bowl': 'bowl (target)', 'container': 'container (start)', 'candle': 'candlestick'}
for n, xo, yo, r, zt in OBS:
    if n == 'candle base':
        a.add_patch(Circle((yo * 100, xo * 100), r * 100, fc='0.85', ec='0.35', lw=0.6, zorder=3)); continue
    a.add_patch(Circle((yo * 100, xo * 100), r * 100, fc='0.75' if n == 'candle' else '0.85', ec='0.35', lw=0.6, zorder=3))
    rb = r * 100 + MARGIN * 100 + (5.24 - 3.0 if n == 'candle' else 0)   # candle: base cylinder is the wider boundary
    a.add_patch(Circle((yo * 100, xo * 100), (r + MARGIN) * 100 if n != 'candle' else (0.0524 + MARGIN) * 100,
                       fc='none', ec=INK, lw=0.6, ls=(0, (1.2, 1.2)), zorder=3))
a.text(15.6, 44.6, 'bowl', ha='center', va='bottom', fontsize=8)
a.text(-1.0, 40.0, 'candlestick', ha='center', va='bottom', fontsize=8)
a.text(-19.0, 43.0, 'container', ha='center', va='bottom', fontsize=8)
a.plot(gy, gx, 'o', ms=5, mfc='white', mec=ORANGE, mew=1.3, zorder=5)
a.plot(ry, rx, 's', ms=5, mfc='white', mec=BLUE, mew=1.3, zorder=5)
a.add_patch(Rectangle((-3, -3), 6, 6, fc='0.4', ec='none', zorder=3)); a.text(4.5, 0, 'arm base', ha='right', va='center', fontsize=ANN)
a.set_xlim(32, -32); a.set_ylim(-5, 49); a.set_aspect('equal')
a.set_xlabel('$y$, to the arm\'s left (cm)'); a.set_ylabel('$x$, away from the base (cm)')
panel_label(a, '(a) Top view')
# ---------------- (b) elevation seen from the arm base: horizontal = y, vertical = height above tray
for v in paths.values():
    P = v['xyz'] * 100; m = v['engaged'] == 1
    b.plot(np.where(m, P[:, 1], np.nan), np.where(m, P[:, 2] - TRAY, np.nan), color=PATHC, lw=0.3, alpha=0.5, zorder=1, rasterized=True)
for n, xo, yo, r, zt in OBS:
    h = zt * 100 - TRAY
    if n == 'candle': h_draw = 35.6   # real stem height; the model adds a margin above (to 38 cm)
    else: h_draw = h
    b.add_patch(Rectangle((yo * 100 - r * 100, 0), 2 * r * 100, h_draw, fc='0.75' if n == 'candle' else '0.85', ec='0.35', lw=0.6, zorder=3))
    if n in ('bowl', 'container'):
        rb = (r + MARGIN) * 100
        b.add_patch(Rectangle((yo * 100 - rb, 0), 2 * rb, h + MARGIN * 100, fc='none', ec=INK, lw=0.6, ls=(0, (1.2, 1.2)), zorder=3))
rb = (0.0524 + MARGIN) * 100
b.plot([-1.0 - rb, -1.0 - rb, -1.0 - 7.0, -1.0 - 7.0], [0, 4.7 + 4 - TRAY, 4.7 + 4 - TRAY, 45], color=INK, lw=0.6, ls=(0, (1.2, 1.2)), zorder=3)
b.plot([-1.0 + rb, -1.0 + rb, -1.0 + 7.0, -1.0 + 7.0], [0, 4.7 + 4 - TRAY, 4.7 + 4 - TRAY, 45], color=INK, lw=0.6, ls=(0, (1.2, 1.2)), zorder=3)
b.axhline(0, color='0.35', lw=0.8, zorder=2)
b.axhline(PLANE_Z * 100 - TRAY, color=INK, lw=0.6, ls=(0, (1.2, 1.2)), zorder=2)
b.text(31, 0.9, 'table boundary', ha='left', va='bottom', fontsize=ANN, color=INK2)
b.plot(gy, gz - TRAY, 'o', ms=5, mfc='white', mec=ORANGE, mew=1.3, zorder=5, label='cups grasped (median)')
b.plot(ry, rz - TRAY, 's', ms=5, mfc='white', mec=BLUE, mew=1.3, zorder=5, label='cups released (median)')
b.plot([], [], color=PATHC, lw=1.2, label='gripper-tip paths, all trials')
b.plot([], [], color=INK, lw=0.6, ls=(0, (1.2, 1.2)), label='enforced boundary (gripper)')
b.set_xlim(32, -32); b.set_ylim(-2, 45); b.set_aspect('equal')
b.set_xlabel('$y$, to the arm\'s left (cm)'); b.set_ylabel('height above tray (cm)')
fig.legend(*b.get_legend_handles_labels(), frameon=False, loc='lower center', ncol=4, bbox_to_anchor=(0.5, -0.09), handlelength=1.8)
panel_label(b, '(b) Front elevation (projected), seen from the base')
fig.savefig('figures/layout.pdf'); fig.savefig('figures/layout.png', dpi=200)
