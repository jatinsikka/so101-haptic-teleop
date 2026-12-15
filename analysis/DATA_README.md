# Study data (Dec 13, 2026)

Four participants, numbered S1–S4 in the order they were tested. The first author ran S1–S3 and the second
author ran S4. Condition orders (4 × 4 Williams square, each sequence once): S1 C1-C2-C4-C3, S2 C3-C4-C2-C1,
S3 C4-C1-C3-C2, S4 C2-C3-C1-C4. Eight counted trials per condition; discarded trials were redone.
A two-trial logging check before the study is not included.

De-identification: no names, contact details, demographics beyond prior experience, session
dates, or clock times. Sample times `t` are seconds from the start of each participant's session, and
`started_s` is each trial's start in seconds from the first trial.

## Conditions

| Code | Constraint (CBF filter) | Boundary force (Touch) | Grip feedback (Hapkit) |
| --- | --- | --- | --- |
| C1 | off | off | off |
| C2 | on | off | off |
| C3 | on | on | off |
| C4 | on | on | on |

In every condition the Touch renders the reach-limit spring and light damping, and contact detection and the
grip lead are active.

## Files

- `raw/S*_trials.csv`: one row per logged trial, written by `trial_logger.py`. The raw logs (90 MB) are not in git:
  download `raw_logs_S1-S4.zip` from the repository's `study-data` release and unzip it here, as `analysis/raw/`.
- `raw/S*_samples.csv`: every sample during a trial, about 100 Hz.
- `participants.csv`: condition order, experimenter, prior human-machine-interface and VR experience
  (1 = none), posture, practice time, whether the session ran after the obstacle-jitter software update.
- `tlx.csv`: raw NASA-TLX subscales and their mean per participant and condition, read from the paper forms to the
  nearest 5-point mark.
- `collisions_observed.csv`: collisions counted live by the experimenter on paper, per trial. A collision is contact
  of the arm or the held cups with the candlestick, or with the sides or edges of the bowl or container. Cups set
  down on the top of the start or target object are not counted.
- `trials_master.csv`, `planned_metrics_by_trial.csv`, `trials_analysis.csv`, `participant_condition_means.csv`,
  `grasp_release_positions.csv`: outputs of the scripts (see `README.md`).

## Main columns

Samples: `engaged` (stylus button held), `cmd_h_m` and `real_h_m` (commanded and measured gripper-tip height above
the table plane, m), `force_N` (stylus force), `filter_on`, `clearance_m` (commanded arm to the nearest obstacle
margin; negative = inside), `q_*` (joint angles, rad), `load_*` (servo load, fraction of full scale), `grip_xh_cm`
(Hapkit handle position), `grip_d_cm` (handle travel past contact), `grip_lead_ticks` (commanded grip lead, servo
encoder counts), `grip_contact` (contact detected), `grip_feedback` (wall rendered on the Hapkit).

Derived (trials_master.csv): `obstacle_contacts_model` (commanded arm model more than 10 mm into a margin, so a
link's modeled surface reaches the obstacle, while continuously engaged), `obstacle_entries_2mm`,
`time_inside_margin_s`, `engage_count` (clutch presses), `load_hold` and `lead_hold` (means from 0.3 s after each
contact onset until release), `block` (position of the condition in the session), `exclude_proposed`.

## Known issues

- Logger columns not used as-is: `table_hits` (always 0), `margin_entries` and `min_clearance_mm` (count numerical
  dips at a boundary and re-engage resets; use the derived columns). `peak_force_N` is non-zero in C1 and C2
  because of the reach-limit spring and damping.
- Excluded trials: discarded trials and three accidental starts (S2 run 2, S4 runs 11 and 20), 3 of 128.
- S4 C4: contact detected in 1 of 8 trials, so grip comparisons use S1–S3.
- Crushes and drops were key presses by two experimenters using the same criteria.
- S4 C2 trials 1–5: drops were missed in the logs during the session. The second author's counts (2, 3, 0, 1, 2)
  replace the logged values as per-trial totals; logged values are kept in `drops_logged`.
- S4 observed collisions: one each in C2 trial 2, C3 trial 3, and C1 trial 7 by the experimenter's numbering, all
  contacts of the held cups. Mapped to logger trials C2-2, C3-4, and C1-8, because C3-3 and C1-4 were accidental
  starts.
- S1 ran before a software update that limited the contact vibration to one per approach and computed the exact
  closest point of each arm link to an obstacle.
