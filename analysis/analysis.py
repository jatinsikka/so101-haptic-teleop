"""Experiment 1 analysis. Inputs: trials_master.csv (build_dataset.py), collisions_observed.csv (experimenter
paper records), planned_metrics_by_trial.csv (planned_metrics.py), tlx.csv.
Outputs: results_tables.md, participant_condition_means.csv, trials_analysis.csv. Hypothesis labels follow the final report
(H1a-c boundaries, H2a-c grip)."""
import pandas as pd, numpy as np, warnings, os
from scipy import stats
import statsmodels.formula.api as smf
import statsmodels.api as sm
warnings.filterwarnings('ignore')
os.makedirs('figures', exist_ok=True)
M = pd.read_csv('trials_master.csv')
OBS = pd.read_csv('collisions_observed.csv')
K = M[~M.exclude_proposed].copy()
K = K.merge(OBS[['participant', 'condition', 'trial', 'observed_collisions']], on=['participant', 'condition', 'trial'], how='left')
PLN = pd.read_csv('planned_metrics_by_trial.csv').drop(columns='condition')
K = K.merge(PLN, on=['participant', 'run'], how='left')
K['grip_detected'] = (K.grip_contacts > 0).astype(int)
K['lead_c'] = K.lead_hold
K['load_c'] = K.load_hold
K['closure_c'] = K.max_grip_d_cm.where(K.grip_detected == 1)
K['log_time'] = np.log(K.duration_s)
K['fail'] = K.crushes + K.drops
K.to_csv('trials_analysis.csv', index=False)

metrics = {  # column: label
    'duration_s': 'Completion time (s)', 'engaged_s': 'Engaged time (s)', 'engage_count': 'Clutch presses / trial',
    'observed_collisions': 'Observed obstacle collisions / trial', 'obstacle_contacts_model': 'Model obstacle contacts / trial',
    'bnd_total': 'Planned: real tip inside a boundary / trial', 'bnd_candle': 'Planned, candlestick only / trial',
    'table_viol': 'Table-plane violations / trial',
    'peak_force_N': 'Peak Touch force (N)', 'grip_detected': 'Grip contact detected (fraction of trials)',
    'load_c': 'Servo load, steady hold', 'lead_c': 'Grip lead, steady hold (ticks)', 'closure_c': 'Closure past contact (cm)',
    'crushes': 'Crushes / trial', 'drops': 'Drops / trial', 'fail': 'Crushes + drops / trial'}
PM = K.groupby(['participant', 'condition'])[list(metrics) + ['log_time']].mean()  # log_time mean -> geometric mean time
PM.to_csv('participant_condition_means.csv')
out = ['# Experiment 1 results (trials excluded: discarded + accidental starts)\n',
       f'Trials analysed: {len(K)} ({K.groupby("participant").size().to_dict()})\n']
# table: mean +- SD over participant means
rows = []
for col, lab in metrics.items():
    pm = PM[col].unstack()
    r = {'Metric': lab, 'n': int(pm.notna().all(axis=1).sum())}
    for c in [1, 2, 3, 4]:
        v = pm[c].dropna(); r[f'C{c}'] = f'{v.mean():.2f} ± {v.std(ddof=1):.2f}' if len(v) > 1 else (f'{v.mean():.2f}' if len(v) else '-')
    rows.append(r)
out.append('## Mean ± SD over participant means\n' + pd.DataFrame(rows).to_markdown(index=False) + '\n')
out.append('## Per participant x condition means\n' + PM.round(2).to_markdown() + '\n')
# totals
tot = K.groupby('condition').agg(trials=('run', 'size'), crushes=('crushes', 'sum'), drops=('drops', 'sum'),
                                 obs_coll=('observed_collisions', 'sum'), obs_trials=('observed_collisions', lambda x: x.notna().sum()),
                                 trials_with_obs_coll=('observed_collisions', lambda x: (x > 0).sum()),
                                 model_contact_trials=('obstacle_contacts_model', lambda x: (x > 0).sum()),
                                 grip_detected_trials=('grip_detected', 'sum'))
out.append('## Totals per condition\n' + tot.to_markdown() + '\n')

def paired(col, a, b, label, log=False):
    pm = PM['log_time' if log else col].unstack()[[a, b]].dropna()
    x, y = pm[a].values, pm[b].values  # for time: per-participant mean log time (geometric means)
    d = y - x; n = len(d)
    m, sd = d.mean(), d.std(ddof=1)
    ci = stats.t.ppf(0.975, n - 1) * sd / np.sqrt(n) if n > 1 else np.nan
    try: w = stats.wilcoxon(x, y, method='exact').pvalue
    except Exception: w = np.nan
    s = (f'{label}: C{a} {np.exp(x).mean() if log else x.mean():.2f} vs C{b} {np.exp(y).mean() if log else y.mean():.2f}; '
         + (f'ratio C{b}/C{a} = {np.exp(m):.2f} (95% CI {np.exp(m-ci):.2f}-{np.exp(m+ci):.2f})' if log else
            f'diff C{b}-C{a} = {m:.2f} (95% CI {m-ci:.2f} to {m+ci:.2f})')
         + f', dz = {m/sd if sd > 0 else np.nan:.2f}, n = {n}, direction {int((d<0).sum())}/{n} lower in C{b}, Wilcoxon p = {w:.3f}')
    return s, pm
out.append('## Planned comparisons (participant means; Wilcoxon exact, n = 4 -> min p 0.125)')
for args in [('observed_collisions', 1, 2, 'H1a primary: observed collisions/trial', False),
             ('bnd_total', 1, 2, 'H1a planned metric: real tip inside a boundary/trial', False),
             ('bnd_candle', 1, 2, 'H1a planned metric, candlestick only', False),
             ('obstacle_contacts_model', 1, 2, 'H1a secondary: model obstacle contacts/trial', False),
             ('duration_s', 1, 2, 'H1b primary (margin 15%): completion time', True),
             ('duration_s', 2, 3, 'H1c primary: completion time', True),
             ('lead_c', 3, 4, 'H2a primary (planned): grip lead (= servo tracking error), steady hold', False),
             ('load_c', 3, 4, 'H2a independent check: servo load reading, steady hold', False),
             ('lead_c', 1, 4, 'C1 vs C4: grip lead', False),
             ('load_c', 1, 4, 'C1 vs C4: servo load', False),
             ('closure_c', 3, 4, 'H2a secondary: closure past contact', False),
             ('drops', 3, 4, 'H2b primary (descriptive): drops/trial', False),
             ('crushes', 3, 4, 'H2b secondary: crushes/trial', False),
             ('duration_s', 3, 4, 'H2c primary (margin 15%): completion time', True)]:
    s, _ = paired(*args); out.append('- ' + s)
# Grip feedback for the participants who received it (S4 had contact detected in 1 of 8 C4 trials)
out.append('\n## Grip comparisons, S1-S3 only (S1-S3; S4 received grip feedback in one C4 trial)')
_PM = PM; PM = PM.loc[['S1', 'S2', 'S3']]
for args in [('lead_c', 3, 4, 'H2a primary: grip lead', False), ('load_c', 3, 4, 'H2a check: servo load', False),
             ('closure_c', 3, 4, 'closure past contact', False), ('fail', 3, 4, 'crushes + drops / trial', False),
             ('lead_c', 1, 4, 'C1 vs C4: grip lead', False), ('load_c', 1, 4, 'C1 vs C4: servo load', False)]:
    s_, _ = paired(*args); out.append('- ' + s_)
PM = _PM
# mixed / GLM models with practice (block) and participant
out.append('\n## Trial-level models (participant random intercept or fixed effect; block = order position)')
for col, lab in [('log_time', 'log completion time'), ('lead_c', 'grip lead in contact'), ('load_c', 'servo load in contact')]:
    d = K.dropna(subset=[col])
    f = smf.mixedlm(f'{col} ~ C(condition, Treatment(2)) + block', d, groups=d.participant).fit(reml=True)
    pr = f.params.filter(like='condition').to_dict(); ci = f.conf_int().loc[list(pr)]; pv = f.pvalues[list(pr)]
    txt = '; '.join(f'{k.split("[T.")[1][:-1].join(["C",""])} vs C2: {v:+.3f} [{ci.loc[k,0]:+.3f}, {ci.loc[k,1]:+.3f}] p={pv[k]:.3f}' for k, v in pr.items())
    out.append(f'- {lab} ~ condition + block + (1|participant): {txt}; block {f.params["block"]:+.3f} p={f.pvalues["block"]:.3f}'
               + ('  (log scale: exp(coef) = ratio)' if col == 'log_time' else ''))
for col, lab in [('observed_collisions', 'observed collisions'), ('obstacle_contacts_model', 'model obstacle contacts'),
                 ('bnd_total', 'planned: tip inside a boundary'), ('bnd_candle', 'planned, candlestick only'),
                 ('crushes', 'crushes'), ('drops', 'drops')]:
    d = K.dropna(subset=[col])
    try:
        g = smf.glm(f'{col} ~ C(condition) + block + C(participant)', d, family=sm.families.Poisson()).fit()
        pr = g.params.filter(like='condition'); ci = g.conf_int().loc[pr.index]
        txt = '; '.join(f'C{k.split("[T.")[1][:-1]} vs C1: RR {np.exp(v):.2f} [{np.exp(ci.loc[k,0]):.2f}, {np.exp(ci.loc[k,1]):.2f}] p={g.pvalues[k]:.3f}' for k, v in pr.items())
        out.append(f'- Poisson GLM {lab} ~ condition + block + participant: {txt}')
    except Exception as e:
        out.append(f'- Poisson GLM {lab}: failed ({e})')
# workload
TL = pd.read_csv('tlx.csv'); tp = TL.pivot(index='participant', columns='condition', values='raw_tlx_mean')
out.append('\n## NASA-TLX (raw mean of six subscales)\n' + tp.to_markdown() + '\n')
out.append('Mean ± SD: ' + ', '.join(f'C{c} {tp[c].mean():.1f} ± {tp[c].std():.1f}' for c in [1, 2, 3, 4])
           + f"; block means {TL.groupby('block').raw_tlx_mean.mean().round(1).tolist()}")
d = tp[4] - tp[3]; out.append(f'C4 - C3: {d.round(1).tolist()}, dz = {d.mean()/d.std():.2f}')
open('results_tables.md', 'w').write('\n'.join(out))
print('\n'.join(out))
