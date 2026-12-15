# Study analysis

Scripts and de-identified data for the user study in the final report, *Whole-Arm Boundary Constraints and
Servo-Telemetry Grip Feedback for Haptic Teleoperation of a Low-Cost Arm* (ME 384R, UT Austin, Fall 2026).
This folder has no `package.xml` or `setup.py`, so `colcon build` ignores it.

## Run order

Run from this folder (`cd analysis`). Each step reads the previous step's output. Steps 1, 2, 4 and 5 need the
raw logs: download `raw_logs_S1-S4.zip` from the `study-data` release and unzip it here (`analysis/raw/`).
Without them, `analysis.py`, `figures.py` (Fig. 5) and `fig_setup.py` (Fig. 1) still run from the committed CSVs.

| Step | Script | Reads | Writes |
| --- | --- | --- | --- |
| 1 | `build_dataset.py` | `raw/S*_trials.csv`, `raw/S*_samples.csv` | `trials_master.csv` |
| 2 | `planned_metrics.py` | raw samples, `trials_master.csv` | `planned_metrics_by_trial.csv` |
| 3 | `analysis.py` | `trials_master.csv`, `collisions_observed.csv`, `planned_metrics_by_trial.csv`, `tlx.csv` | `trials_analysis.csv`, `participant_condition_means.csv`, `results_tables.md` |
| 4 | `build_paths.py` | raw samples, `trials_master.csv` | `paths.pkl` (about 66 MB, not committed), `grasp_release_positions.csv` |
| 5 | `discussion_checks.py` | `trials_analysis.csv`, `grasp_release_positions.csv`, raw samples | printed numbers used in the Discussion |
| 6 | `fig_setup.py`, `fig_layout.py`, `fig_behavior.py`, `figures.py` | the files above, `figures/photos/` | `figures/setup`, `layout`, `behavior`, `results_exp1` (.pdf, .png) = report Figs. 1, 3, 4, 5 |

Shared modules: `figstyle.py` (colors, sizes, obstacle geometry), `fk.py` and `fkv.py` (forward kinematics of the
gripper tip from `../src/so101_description/urdf/so101.urdf`).

Requirements: Python 3.10+, numpy, pandas, scipy, statsmodels, matplotlib, Pillow (`pip install -r requirements.txt`).

## Where the report's numbers come from

- Table III and the per-participant values in Fig. 5: `results_tables.md` (mean ± SD over participant means).
- Table IV and the hypothesis statements in Sec. IV-B: the hypothesis lines in `results_tables.md`.
- Characterization (Sec. IV-A) and Discussion numbers: `trials_analysis.csv` and `discussion_checks.py`.

## Reproducibility check

Running steps 1–6 reproduces every number in `results_tables.md` and every figure pixel for pixel. One difference
from the working copy used for the report: the release position of S2 trial run 1 in `grasp_release_positions.csv`
is now the last contact sample, as for all other trials. It changes no reported number or figure.

See `DATA_README.md` for the data files and column definitions.
