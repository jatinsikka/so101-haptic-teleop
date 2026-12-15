"""Supporting numbers for the Discussion (v23): grasp height and gripper pitch at contact onset,
commanded-arm time at a boundary, and collisions, failures, and completion time by session block.
Inputs: trials_analysis.csv, grasp_release_positions.csv, raw/S*_samples.csv, fk.py (URDF chain)."""
import numpy as np, pandas as pd
from scipy.stats import spearmanr
import fk

t = pd.read_csv('trials_analysis.csv')
keep = {(p, r): c for p, r, c in zip(t.participant, t.run, t.condition)}

def frames(qd):
    T = np.eye(4); out = {}
    for j in fk.chain:
        o = j.find('origin'); M = np.eye(4)
        M[:3, :3] = fk.rpy([float(v) for v in o.get('rpy').split()]); M[:3, 3] = [float(v) for v in o.get('xyz').split()]
        T = T @ M
        if j.get('type') == 'revolute':
            R = np.eye(4); R[:3, :3] = fk.axrot([float(v) for v in j.find('axis').get('xyz').split()], qd[fk.NAMES[j.get('name')]]); T = T @ R
        out[j.get('name')] = T[:3, 3].copy()
    return out, T[:3, 3]

grasp, bound = [], []
for p in ['S1', 'S2', 'S3', 'S4']:
    S = pd.read_csv(f'raw/{p}_samples.csv')
    for r, g in S.groupby('run'):
        if (p, r) not in keep: continue
        c = keep[(p, r)]
        on = np.where(np.diff((g.grip_contact.values > 0).astype(int)) == 1)[0]
        if len(on):
            row = g.iloc[on[0] + 1]
            fr, tip = frames({v: row[v] for v in fk.NAMES.values()})
            v = tip - fr['wrist_flex']
            grasp.append(dict(p=p, c=c, pitch_deg=np.degrees(np.arctan2(-v[2], np.hypot(v[0], v[1]))), z_cm=tip[2] * 100))
        dt = np.clip(np.diff(g.t.values, append=g.t.values[-1]), 0, 0.05); e = g.engaged.values > 0
        at = (g.clearance_m.values < 0.002) & e
        bound.append(dict(p=p, c=c, at_s=(dt * at).sum(), eng_s=(dt * e).sum()))

G = pd.DataFrame(grasp); B = pd.DataFrame(bound)
print('gripper pitch at grasp (deg below horizontal), participant medians'); print(G.groupby(['p', 'c']).pitch_deg.median().unstack().round(0))
print('grasp height (cm), participant medians'); m = G.groupby(['p', 'c']).z_cm.median().unstack(); print(m.round(1)); print(m.mean().round(1))
gl = pd.read_csv('grasp_release_positions.csv').rename(columns={'p': 'participant'}).merge(t[['participant', 'run', 'condition', 'lead_hold']], on=['participant', 'run'])
for c in [1, 2, 3, 4]:
    s = gl[gl.condition == c]; print('C%d grasp height vs lead, Spearman' % c, round(spearmanr(s.gz, s.lead_hold, nan_policy='omit').correlation, 2))
b = B.groupby(['p', 'c'])[['at_s', 'eng_s']].mean(); b['frac'] = b.at_s / b.eng_s
print('time at a boundary per trial (s)'); print(b.at_s.unstack().round(2)); print(b.frac.unstack().round(3))
t['fail'] = t.crushes + t.drops
print('by block: collisions', t.groupby('block').observed_collisions.sum().to_dict(), 'failures/trial', t.groupby('block').fail.mean().round(2).to_dict(),
      'geo time', t.groupby('block').duration_s.apply(lambda x: np.exp(np.log(x).mean())).round(1).to_dict())
