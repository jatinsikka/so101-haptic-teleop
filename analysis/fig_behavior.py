"""Fig: system behaviour during the study (4 panels): boundary filter and force, constraint across trials,
grip load around contact, and validity of the load as a grip measure."""
import pickle, numpy as np, pandas as pd
from figstyle import *
from scipy import stats
paths = pickle.load(open('paths.pkl', 'rb'))
T = pd.read_csv('trials_analysis.csv'); T = T[~T.exclude_proposed]

def deepest(v):
    """deepest point of the commanded arm inside a margin, over engaged periods that start outside the margins"""
    e, c = v['engaged'], v['clr']; seg = np.cumsum(np.r_[1, np.diff(e) != 0]); best = None
    for k in np.unique(seg[e == 1]):
        m = np.where(seg == k)[0]
        if c[m[0]] < 0: continue
        i = m[np.argmin(c[m])]
        if best is None or c[i] < c[best]: best = i
    return best

def refline(ax, y):
    ax.axhline(y, color='0.55', lw=0.5, ls=(0, (2, 2)), zorder=1)

fig = plt.figure(figsize=(TEXTW, 2.35))
outer = fig.add_gridspec(1, 4, wspace=0.62, width_ratios=[1, 1, 1, 1])
# (a) one C3 approach: clearance (top) and stylus force (bottom), shared time
ga = outer[0].subgridspec(2, 1, hspace=0.12, height_ratios=[1, 1])
a1, a2 = fig.add_subplot(ga[0]), fig.add_subplot(ga[1])
v = paths[('S3', 24)]; i = deepest(v); t = v['t'] - v['t'][i]; w = (t > -2.0) & (t < 2.0)
col = COND_COLOR[3]
a1.plot(t[w], v['clr'][w] * 1000, color=col, lw=1.1); refline(a1, 0)
a1.text(-1.95, -0.8, 'margin edge', ha='left', va='top', fontsize=ANN, color=INK2)
a1.set_ylim(-5, 22); a1.set_xlim(-2, 2); a1.set_ylabel('clearance\n(mm)'); a1.tick_params(labelbottom=False)
a2.plot(t[w], v['force'][w], color=col, lw=1.1)
a2.set_ylim(0, 0.6); a2.set_xlim(-2, 2); a2.set_ylabel('stylus\nforce (N)'); a2.set_xlabel('time from closest approach (s)')
a1.set_title('(a) Boundary approach', loc='left')
# (b) closest approach of the commanded arm, every trial
b = fig.add_subplot(outer[1]); rng = np.random.default_rng(3); vals = {c: [] for c in [1, 2, 3, 4]}
for key, vv in paths.items():
    j = deepest(vv)
    if j is not None: vals[vv['cond']].append(vv['clr'][j] * 1000)
for c in [1, 2, 3, 4]:
    y = np.array(vals[c]); x = c + rng.uniform(-0.18, 0.18, len(y))
    b.plot(x, np.maximum(y, -47), 'o', ms=2.4, color=COND_COLOR[c], alpha=0.8, mec='white', mew=0.3, zorder=3)
    b.hlines(np.median(y), c - 0.3, c + 0.3, color=INK, lw=1.2, zorder=4)
refline(b, 0); refline(b, -10)
far = sorted(x for x in vals[1] if x < -47)
b.annotate(f'{len(far)} below ({", ".join(f"{x:.0f}".replace("-", chr(8722)) for x in far)})', xy=(1.0, -47), xytext=(1.35, -45),
           fontsize=ANN, color=INK2, va='center', arrowprops=dict(arrowstyle='-', lw=0.4, color='0.5'))
b.set_xticks([1, 2, 3, 4], ['C1', 'C2', 'C3', 'C4']); b.set_xlim(0.5, 4.5); b.set_ylim(-50, 40); b.tick_params(axis='x', length=0)
b.set_ylabel('closest clearance to margin (mm)'); b.set_title('(b) Closest approach', loc='left')
# (c) gripper servo load around contact, C3 vs C4 (S2)
c = fig.add_subplot(outer[2])
for key, lab in [(('S2', 7), 'C3'), (('S2', 13), 'C4')]:
    vv = paths[key]; on = np.where(np.diff((vv['contact'] > 0).astype(int)) == 1)[0][0] + 1
    tt = vv['t'] - vv['t'][on]; w = (tt > -0.5) & (tt < 3.0)
    c.plot(tt[w], vv['load'][w], color=COND_COLOR[vv['cond']], lw=1.1, label=lab)
c.axvspan(0, 0.3, color='0.92', lw=0, zorder=0); refline(c, 0.5)
c.text(2.95, 0.515, 'reading limit', ha='right', va='bottom', fontsize=ANN, color=INK2)
c.text(0.34, 0.03, 'excluded', fontsize=ANN, color=INK2, va='bottom')
c.set_xlim(-0.5, 3); c.set_ylim(0, 0.62); c.set_xlabel('time from contact (s)'); c.set_ylabel('servo load (fraction)')
c.legend(frameon=False, loc='center right', bbox_to_anchor=(1.0, 0.6), handlelength=1.2)
c.set_title('(c) Servo load at contact', loc='left')
# (d) load vs commanded lead, one point per trial
d = fig.add_subplot(outer[3]); dd = T.dropna(subset=['load_c', 'lead_c'])
for k in [1, 2, 3, 4]:
    s = dd[dd.condition == k]
    d.plot(s.lead_c, s.load_c, 'o', ms=2.4, color=COND_COLOR[k], alpha=0.85, mec='white', mew=0.3, label=f'C{k}')
rho = stats.spearmanr(dd.lead_c, dd.load_c).correlation
d.text(0.97, 0.04, f'$\\rho$ = {rho:.2f}\n{len(dd)} trials', transform=d.transAxes, ha='right', va='bottom', fontsize=ANN, color=INK2)
d.set_xlabel('grip lead while holding (ticks)'); d.set_ylabel('servo load (fraction)')
d.legend(frameon=False, loc='upper left', ncol=2, handletextpad=0.1, columnspacing=0.4, markerscale=1.3, borderaxespad=0.1)
d.set_title('(d) Load vs. lead', loc='left')
fig.savefig('figures/behavior.pdf'); fig.savefig('figures/behavior.png', dpi=200)
