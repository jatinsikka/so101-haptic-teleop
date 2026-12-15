"""Shared style for the report figures (IEEE two-column: column 3.5 in, text width 7.16 in).
Times-like serif (TeX Gyre Termes) to match the body text; hairline axes; recessive grid.
Participants are identified by marker shape on neutral gray (four hues cannot pass the all-pairs
colour-vision check); colour is reserved for conditions/comparisons, from the validated palette."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
import glob
for f in glob.glob('/usr/share/texmf/fonts/opentype/public/tex-gyre/texgyretermes-*.otf'):
    fm.fontManager.addfont(f)
plt.rcParams.update({
    'font.family': 'TeX Gyre Termes', 'mathtext.fontset': 'stix',
    'font.size': 8.5, 'axes.titlesize': 8.5, 'axes.labelsize': 8.5, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
    'legend.fontsize': 8, 'axes.linewidth': 0.6, 'xtick.major.width': 0.6, 'ytick.major.width': 0.6,
    'xtick.major.size': 2.5, 'ytick.major.size': 2.5, 'axes.spines.top': False, 'axes.spines.right': False,
    'axes.titleweight': 'normal', 'axes.titlelocation': 'left', 'axes.titlepad': 4,
    'savefig.dpi': 300, 'savefig.bbox': 'tight', 'savefig.pad_inches': 0.02, 'pdf.fonttype': 3,
    'lines.linewidth': 1.0, 'grid.linewidth': 0.4, 'grid.color': '0.88',
})
# validated categorical slots (light mode); slots 1-3 pass all-pairs CVD checks
BLUE, ORANGE, AQUA = '#257de0', '#f47230', '#00b894'
INK, INK2, GRAY = '#191919', '#666666', '#9a9a9a'
COND_COLOR = {1: '#8c8c8c', 2: BLUE, 3: AQUA, 4: ORANGE}   # C1 neutral (baseline), then slots 1-3
P = ['S1', 'S2', 'S3', 'S4']
LAB = {p: f'S{i+1}' for i, p in enumerate(P)}
MK = dict(zip(P, ['o', 's', '^', 'D']))
# participant colours: validated all-pairs (normal-vision >= 20.5, CVD >= 15.6) and disjoint from the condition hues;
# always paired with marker shape (secondary encoding) and a darker marker edge (two hues are below 3:1 on white)
PCOL = dict(zip(P, ['#6a4ce2', '#008a17', '#ee7fac', '#f2a600']))
PEDGE = dict(zip(P, ['#3d2a99', '#005a0f', '#b8467a', '#a86f00']))
COLW, TEXTW = 3.5, 7.16
OBS = [('bowl', 0.325, 0.156, 0.0746, 0.0794), ('candle base', 0.302, -0.010, 0.0524, 0.0470),
       ('candle', 0.302, -0.010, 0.0300, 0.4001), ('container', 0.317, -0.190, 0.0683, 0.1969)]
MARGIN = 0.04   # 1 cm margin + 3 cm link half-width
TRAY_Z, PLANE_Z = 0.019, 0.024
ANN = 7.5   # minimum annotation size (pt)
def panel_label(ax, s):
    ax.set_title(s, loc='left', fontsize=8)
