"""Per-trial time series and grasp/release positions for the figures and the Discussion checks.
Inputs: raw/S*_samples.csv, trials_master.csv (build_dataset.py). Outputs:
  paths.pkl                    {(participant, run): dict of arrays} for every analyzed trial; t is seconds from the
                               trial's first sample, xyz the real gripper tip from forward kinematics (m, arm frame)
  grasp_release_positions.csv  real tip at the first contact onset (gx, gy, gz) and at the last contact sample
                               (rx, ry, rz), for trials in which contact was detected"""
import pickle, numpy as np, pandas as pd
from fkv import tip_v

M = pd.read_csv('trials_master.csv'); keep = M[~M.exclude_proposed]
FIELDS = dict(engaged='engaged', clr='clearance_m', force='force_N', filt='filter_on', cmd_h='cmd_h_m', real_h='real_h_m',
              d='grip_d_cm', lead='grip_lead_ticks', load='load_gripper', contact='grip_contact', fb='grip_feedback',
              xh='grip_xh_cm', q='q_gripper')
paths, gr = {}, []
for p in sorted(keep.participant.unique()):
    S = pd.read_csv(f'raw/{p}_samples.csv')
    for _, r in keep[keep.participant == p].iterrows():
        d = S[S.run == r.run]
        v = dict(cond=int(r.condition), t=d.t.values - d.t.values[0], xyz=tip_v(d))
        v.update({k: d[c].values for k, c in FIELDS.items()})
        paths[(p, int(r.run))] = v
        c = v['contact']
        if (c == 1).any():
            on = np.where(np.diff(c) == 1)[0]   # first contact onset (a trial that starts in contact uses its first new onset)
            g = v['xyz'][on[0] + 1] if len(on) else v['xyz'][0]
            rl = v['xyz'][np.where(c == 1)[0][-1]]
            gr.append(dict(p=p, run=int(r.run), gx=g[0], gy=g[1], gz=g[2], rx=rl[0], ry=rl[1], rz=rl[2]))
pickle.dump(paths, open('paths.pkl', 'wb'))
pd.DataFrame(gr).to_csv('grasp_release_positions.csv', index=False)
print(len(paths), 'trials;', len(gr), 'with contact')
