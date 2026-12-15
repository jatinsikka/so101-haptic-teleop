"""Builds the Experiment 1 master tables from the raw logger CSVs (raw/ is never modified).
Output: trials_master.csv (one row per logged trial, raw + derived + flags + proposed exclusions).
participants.csv, tlx.csv, and collisions_observed.csv are hand-entered from the paper records."""
import pandas as pd, numpy as np
P = ['S1', 'S2', 'S3', 'S4']
ORDER = {'S1': [1, 2, 4, 3], 'S2': [3, 4, 2, 1], 'S3': [4, 1, 3, 2], 'S4': [2, 3, 1, 4]}
rows = []
for p in P:
    T = pd.read_csv(f'raw/{p}_trials.csv')
    S = pd.read_csv(f'raw/{p}_samples.csv')
    T['block'] = [ORDER[p].index(c) + 1 for c in T.condition]
    for _, r in T.iterrows():
        s = S[S.run == r.run]
        e = s[s.engaged == 1]
        d = dict(participant=p, run=r.run)
        if len(e):
            c = e.clearance_m.values
            eng = s.engaged.values; cl = s.clearance_m.values
            def entries(thr):  # entries from outside the margin to > thr inside it, while continuously engaged;
                n, armed = 0, False   # a re-engage resets the commanded arm to the (sagging) real arm: not counted
                for i in range(1, len(cl)):
                    if not eng[i]: continue
                    if not eng[i - 1]: armed = cl[i] >= 0; continue
                    if cl[i] >= 0: armed = True
                    elif cl[i] < -thr and armed: n += 1; armed = False
                return n
            engages = int(((eng[1:] == 1) & (eng[:-1] == 0)).sum()) + int(eng[0] == 1)
            d['engage_count'] = engages
            inside = e[e.clearance_m < -0.002]
            d.update(start_inside_margin=bool(c[0] < -0.002), obstacle_entries_2mm=entries(0.002),
                     obstacle_contacts_model=entries(0.010),  # modeled arm reaches the obstacle surface (10 mm = margin)
                     time_inside_margin_s=round(len(inside) * 0.01, 2),
                     min_real_tip_above_wall_mm=round(1000 * e.real_h_m.min(), 1),
                     mean_cmd_minus_real_h_mm=round(1000 * (e.cmd_h_m - e.real_h_m).mean(), 1))
            k = e[e.grip_contact == 1]
            if len(k):  # steady hold: contact samples more than 0.3 s after each contact onset (impact transient skipped)
                kk = k.copy(); ep = (kk.t.diff() > 0.05).cumsum(); hold = kk[(kk.t - kk.groupby(ep).t.transform('min')) > 0.3]
                d['load_hold'] = round(hold.load_gripper.mean(), 3) if len(hold) >= 20 else np.nan
                d['lead_hold'] = round(hold.grip_lead_ticks.mean(), 1) if len(hold) >= 20 else np.nan
            d.update(contact_samples=len(k), mean_lead_contact=round(k.grip_lead_ticks.mean(), 1) if len(k) else np.nan,
                     mean_load_contact_samples=round(k.load_gripper.mean(), 3) if len(k) else np.nan,
                     min_handle_xh_cm=round(e.grip_xh_cm.min(), 2), grip_feedback_on=round(e.grip_feedback.mean(), 2))
        rows.append(d)
    rows_T = T
    rows_T['experimenter'] = 'Jatin' if p == 'S4' else 'James'
    if p == P[0]: allT = [rows_T]
    else: allT.append(rows_T)
D = pd.DataFrame(rows)
M = pd.concat(allT).merge(D, on=['participant', 'run'], how='left')
# flags (review against video before excluding)
M['flag'] = ''
def flag(p, run, txt): M.loc[(M.participant == p) & (M.run == run), 'flag'] += txt + '; '
flag('S2', 2, 'likely accidental start: 1.97 s, no grasp')
flag('S2', 3, 'suspect: 17.7 s, no grasp detected (check video)')
flag('S4', 11, 'likely accidental start: 9.2 s, 2.6 s engaged, no grasp')
flag('S4', 20, 'likely accidental start: 1.5 s, no grasp')
flag('S4', 6, 'grasp_time 0.0: cup may already have been in the gripper at start (check video)')
M.loc[M.grip_contacts == 0, 'flag'] += 'no grip contact detected; '
M.loc[(M.participant == 'S4') & (M.condition == 2) & (M.trial <= 5), 'flag'] += 'drops overridden from Jatin email (confirm); '
# drop corrections: Jatin's email gives the S4 C2 trial 1-5 drop counts; read as overriding totals (working
# assumption, to be confirmed by Jatin). Logged values kept in drops_logged.
M['drops_logged'] = M.drops
for t, v in {1: 2, 2: 3, 3: 0, 4: 1, 5: 2}.items():
    M.loc[(M.participant == 'S4') & (M.condition == 2) & (M.trial == t) & (M.result == 'ok'), 'drops'] = v
M['jitter_patch'] = M.participant != 'S1'   # obstacle-jitter patch applied after S1's session
M['exclude_proposed'] = (M.result != 'ok') | M.flag.str.contains('accidental')
M.to_csv('trials_master.csv', index=False)
print(M.groupby(['participant', 'condition']).size().unstack())
print('proposed exclusions:', M[M.exclude_proposed][['participant', 'run', 'condition', 'trial', 'result', 'flag']].to_string(index=False))
