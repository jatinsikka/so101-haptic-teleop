"""Fig: results per participant and condition (row 1: boundaries and time; row 2: grip).
Participants: colour and marker shape (redundant); condition means: black bars (geometric for time)."""
import pandas as pd, numpy as np
from figstyle import *
from matplotlib.lines import Line2D
K = pd.read_csv('trials_analysis.csv')
K['fail'] = K.crushes + K.drops   # cups crushed or dropped per trial
PM = K.groupby(['participant', 'condition']).mean(numeric_only=True)
PB = K.groupby(['participant', 'block']).log_time.mean().to_frame()
X = [1, 2, 3, 4]; XL = ['C1', 'C2', 'C3', 'C4']
LINE = '0.62'

def lines(a, metric, parts=P, hollow=(), geo=False, table=PM, x=X):
    for p in parts:
        y = np.array([table.loc[(p, c), metric] if (p, c) in table.index else np.nan for c in x], float)
        if geo: y = np.exp(y)
        a.plot(x, y, '-', color=PCOL[p], lw=0.8, alpha=0.9, zorder=2)
        for c, v in zip(x, y):
            a.plot(c, v, MK[p], ms=3.8, color=PCOL[p], mfc='white' if (p, c) in hollow else PCOL[p], mec=PEDGE[p], mew=0.6, zorder=3)
    vals = [[table.loc[(p, c), metric] for p in parts if (p, c) in table.index] for c in x]
    m = [np.exp(np.mean(v)) if geo else np.mean(v) for v in vals]
    a.hlines(m, np.array(x) - 0.3, np.array(x) + 0.3, color=INK, lw=1.4, zorder=4)
    a.set_xticks(x, XL); a.set_xlim(0.45, 4.55)
    a.yaxis.grid(True, zorder=0); a.set_axisbelow(True)

def logtime(a):
    a.set_yscale('log'); a.set_ylim(9, 110); a.minorticks_off()
    a.set_yticks([10, 20, 50, 100], ['10', '20', '50', '100']); a.set_ylabel('completion time (s)')

OBSP = [p for p in P if PM.loc[p, 'observed_collisions'].notna().any()]
fig, ax = plt.subplots(2, 3, figsize=(TEXTW, 3.55), gridspec_kw=dict(hspace=0.62, wspace=0.42))
a = ax[0, 0]; lines(a, 'observed_collisions', OBSP); a.set_ylabel('collisions per trial')
panel_label(a, '(a) Observed collisions' + (' (S1–S3)' if len(OBSP) == 3 else ''))
a = ax[0, 1]; lines(a, 'log_time', geo=True); logtime(a); panel_label(a, '(b) Completion time by condition')
a = ax[0, 2]; lines(a, 'log_time', geo=True, table=PB); logtime(a)
a.set_xticks(X, ['1st', '2nd', '3rd', '4th']); a.set_xlabel('position in session', labelpad=1); panel_label(a, '(c) Completion time by block')
a = ax[1, 0]; lines(a, 'lead_c', hollow={('S4', 4)}); a.set_ylabel('grip lead (ticks)'); panel_label(a, '(d) Grip lead while holding')
a = ax[1, 1]; lines(a, 'load_c', hollow={('S4', 4)}); a.set_ylabel('servo load (fraction)')
panel_label(a, '(e) Servo load while holding')
a = ax[1, 2]; lines(a, 'fail', hollow={('S4', 4)}); a.set_ylabel('cups per trial'); a.set_ylim(0, None); panel_label(a, '(f) Cups crushed or dropped')
for a in ax.flat: a.tick_params(axis='x', length=0)
h = [Line2D([], [], marker=MK[p], ls='-', color=PCOL[p], mfc=PCOL[p], mec=PEDGE[p], mew=0.6, ms=4, lw=0.8) for p in P]
h += [Line2D([], [], marker='D', ls='', color=PCOL['S4'], mfc='white', mec=PEDGE['S4'], mew=0.6, ms=4), Line2D([], [], color=INK, lw=1.4)]
l = [LAB[p] for p in P] + ['S4, C4: grip feedback in one trial only', 'mean (geometric for time)']
fig.legend(h, l, loc='lower center', ncol=6, frameon=False, bbox_to_anchor=(0.5, -0.04), handlelength=1.8, columnspacing=1.1)
fig.savefig('figures/results_exp1.pdf'); fig.savefig('figures/results_exp1.png', dpi=200)
