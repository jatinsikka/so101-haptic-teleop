"""Fig: photos of the operator station and the follower workspace, with labels."""
from figstyle import *
from PIL import Image
import numpy as np
A = np.asarray(Image.open('figures/photos/operator_station.jpg'))
B = np.asarray(Image.open('figures/photos/workspace.jpg'))
fig, ax = plt.subplots(1, 2, figsize=(TEXTW, 2.72), gridspec_kw=dict(wspace=0.03))
box = dict(boxstyle='round,pad=0.25', fc='white', ec='none', alpha=0.92)
import matplotlib.patheffects as pe
arrow = dict(arrowstyle='-', lw=0.7, color='0.1', shrinkA=0, shrinkB=2, path_effects=[pe.withStroke(linewidth=1.8, foreground='white')])
def lab(a, txt, xy, xytext, ha='left'):
    a.annotate(txt, xy=xy, xytext=xytext, fontsize=8, color=INK, ha=ha, va='center', bbox=box, arrowprops=arrow)
s = 1800 / 800
a = ax[0]; a.imshow(A); a.set_axis_off()
lab(a, 'Hapkit handle\n(gripper)', (300 * s, 150 * s), (40 * s, 60 * s))
lab(a, 'Arduino and\nmotor driver', (185 * s, 290 * s), (20 * s, 470 * s))
lab(a, 'Geomagic Touch\n(arm)', (640 * s, 200 * s), (560 * s, 40 * s))
lab(a, 'stylus', (430 * s, 495 * s), (520 * s, 560 * s))
a.set_title('(a) Operator station (right-handed setup)', loc='left')
a = ax[1]; a.imshow(B); a.set_axis_off()
lab(a, 'bowl (target)', (230 * s, 330 * s), (30 * s, 200 * s))
lab(a, 'candlestick', (385 * s, 230 * s), (430 * s, 120 * s))
lab(a, 'container (start)', (700 * s, 470 * s), (600 * s, 560 * s))
lab(a, 'SO-101 gripper', (560 * s, 360 * s), (530 * s, 270 * s))
a.set_title('(b) Follower arm and task objects', loc='left')
fig.savefig('figures/setup.pdf', dpi=300); fig.savefig('figures/setup.png', dpi=150)
