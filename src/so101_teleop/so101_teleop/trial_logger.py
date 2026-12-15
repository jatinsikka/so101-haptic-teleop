"""trial_logger -- records study trials, one key per trial, CSVs per participant.

    ros2 run so101_teleop trial_logger --participant P03 --order C2,C4,C1,C3
    options: --trials 10 (per condition)  --out ~/so101_study  --table-gap-mm 5

Run it next to the teleop launch. Keys in THIS terminal:
  space   start a trial / end it as a success
  f       end it as a failure (dropped the cup, gave up, ...)
  c       the gripper crushed the object (counted, the trial keeps running)
  d       the object dropped / slipped out (counted, the trial keeps running)
  x       throw away the running trial, or mark the last one discarded
  q       quit (everything is saved as you go)
The condition is whatever the Touch window is set to (F1-F4). The logger says which one is next and warns
when the window is on another one. Restarting with the same participant continues where it stopped.

Files, outside the repo (participant data, never commit it):
  <out>/<P>/<P>_trials.csv    one row per trial: condition, result, time, penetration, table hits,
                              obstacle clearance, peak force, gripper load, grip (time to grasp, contacts,
                              squeeze past contact, load while holding, crushes, drops) ...
  <out>/<P>/<P>_samples.csv   every sample during trials (~100 Hz): /touch/metrics + joint angles + loads
                              + /hapkit/grip (handle, squeeze d, grip lead, contact, feedback on)
"""

import argparse
import csv
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from so101_teleop.arm import JOINTS

CONDITIONS = {1: "C1 Unassisted", 2: "C2 Constraint (no force)", 3: "C3 Boundary feedback",
              4: "C4 Full system (+ grip feedback)"}
TRIAL_FIELDS = ["run", "participant", "condition", "trial", "result", "started", "duration_s", "engaged_s",
                "penetration_mm", "table_hits", "min_clearance_mm", "margin_entries", "peak_force_N",
                "max_grip_load", "expected_condition",
                "grasp_time_s", "grip_contacts", "grip_contact_s", "max_grip_d_cm", "mean_grip_load_contact",
                "crushes", "drops"]
GRIP_FIELDS = ["grip_xh_cm", "grip_d_cm", "grip_lead_ticks", "grip_contact", "grip_feedback"]  # /hapkit/grip
SAMPLE_FIELDS = (["run", "participant", "condition", "t", "mode", "engaged", "cmd_h_m", "real_h_m", "force_N",
                  "K", "alpha", "filter_on", "clearance_m"] + [f"q_{j}" for j in JOINTS] + [f"load_{j}" for j in JOINTS]
                 + GRIP_FIELDS)
G = 11 + 6 + 6  # where the grip fields start in a sample row


def grip_summary(s, dt):
    """Grip measures from the /hapkit/grip columns of a trial's samples ("" if no Hapkit data)."""
    rows = [row for row in s if len(row) > G + 4 and row[G + 3] == row[G + 3]]  # NaN = no /hapkit/grip
    if not rows:
        return {"grasp_time_s": "", "grip_contacts": "", "grip_contact_s": "", "max_grip_d_cm": "",
                "mean_grip_load_contact": ""}
    contacts, inside, first = 0, False, None
    for row in rows:  # separate grasps
        c = row[G + 3] > 0.5
        if c and not inside:
            contacts += 1
            first = row[0] if first is None else first
        inside = c
    held = [row for row in rows if row[G + 3] > 0.5]
    loads = [abs(row[11 + 6 + 5]) for row in held if row[11 + 6 + 5] == row[11 + 6 + 5]]
    return {"grasp_time_s": round(first - s[0][0], 2) if first is not None else "",
            "grip_contacts": contacts, "grip_contact_s": round(len(held) * dt, 2),
            "max_grip_d_cm": round(max((row[G + 1] for row in rows), default=0.0), 2),
            "mean_grip_load_contact": round(sum(loads) / len(loads), 3) if loads else ""}


class Keys:
    """One key at a time from this terminal, without Enter on Windows."""

    def __init__(self):
        try:
            import msvcrt
            self.msvcrt = msvcrt
        except ImportError:  # elsewhere: type the key, then Enter
            self.msvcrt, self.lines = None, []
            threading.Thread(target=self._read_lines, daemon=True).start()

    def _read_lines(self):
        for line in sys.stdin:
            self.lines.append(line.strip()[:1] or " ")

    def get(self):
        if self.msvcrt:
            return self.msvcrt.getwch().lower() if self.msvcrt.kbhit() else None
        return self.lines.pop(0).lower() if self.lines else None


class TrialLogger(Node):
    def __init__(self, args):
        super().__init__("trial_logger")
        self.p = args.participant
        self.order = [int(c.strip().upper().lstrip("C")) for c in args.order.split(",")] if args.order else []
        self.per_condition = args.trials
        self.table_gap = args.table_gap_mm / 1000.0
        folder = Path(args.out).expanduser() / self.p
        folder.mkdir(parents=True, exist_ok=True)
        self.trials_path = folder / f"{self.p}_trials.csv"
        self.samples_path = folder / f"{self.p}_samples.csv"
        if self.samples_path.exists():  # recorded before the grip columns: keep it, start a new file
            with open(self.samples_path, newline="") as f:
                if next(csv.reader(f), []) != SAMPLE_FIELDS:
                    self.samples_path = folder / f"{self.p}_samples_grip.csv"
                    print(f"Older samples file has other columns: new samples go to {self.samples_path.name}")

        self.trials = []  # every trial so far, rewritten to trials.csv after each change
        if self.trials_path.exists():
            with open(self.trials_path, newline="") as f:
                self.trials = list(csv.DictReader(f))
            print(f"Continuing {self.p}: {len(self.trials)} trials already recorded.")
        new_samples = not self.samples_path.exists()
        self.samples_file = open(self.samples_path, "a", newline="")
        self.samples_csv = csv.writer(self.samples_file)
        if new_samples:
            self.samples_csv.writerow(SAMPLE_FIELDS)

        self.last_metrics = None   # (time received, data)
        self.q, self.load = [float("nan")] * 6, [float("nan")] * 6
        self.grip = [float("nan")] * len(GRIP_FIELDS)
        self.run = None            # the running trial: dict, or None
        self.keys = Keys()
        self.create_subscription(Float64MultiArray, "/touch/metrics", self.on_metrics, 200)
        self.create_subscription(JointState, "/follower/joint_states", self.on_joints, 50)
        self.create_subscription(Float64MultiArray, "/hapkit/grip", self.on_grip, 50)
        self.create_timer(0.05, self.on_timer)
        print(f"Saving to {folder}\n")
        self.prompt()

    # ---- what's next
    def kept(self, cond):
        return sum(1 for t in self.trials if int(t["condition"]) == cond and t["result"] in ("ok", "fail"))

    def expected(self):
        for c in self.order:
            if self.kept(c) < self.per_condition:
                return c
        return None

    def prompt(self):
        c = self.expected()
        if self.order and c is None:
            print("All conditions done. Final ranking + comments, then q.")
        elif c:
            print(f"Next: {CONDITIONS[c]}  (F{c} in the Touch window), trial {self.kept(c) + 1}/{self.per_condition}"
                  f"   [space] start")
        else:
            print("[space] start a trial")

    # ---- ROS
    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        eff = dict(zip(msg.name, msg.effort)) if len(msg.effort) == len(msg.name) else {}
        self.q = [pos.get(j, float("nan")) for j in JOINTS]
        self.load = [eff.get(j, float("nan")) for j in JOINTS]

    def on_grip(self, msg):
        if len(msg.data) >= len(GRIP_FIELDS):
            self.grip = list(msg.data[:len(GRIP_FIELDS)])

    def on_metrics(self, msg):
        d = list(msg.data) + [0.0] * (11 - len(msg.data))  # older touch_node: no condition / clearance
        self.last_metrics = (time.monotonic(), d)
        if self.run is not None:
            self.run["samples"].append(d[:11] + self.q + self.load + self.grip)

    def condition_now(self):
        return int(self.last_metrics[1][9]) if self.last_metrics else 0

    # ---- keys
    def on_timer(self):
        k = self.keys.get()
        if k is None:
            return
        if k == " ":
            self.end("ok") if self.run else self.start()
        elif k == "f" and self.run:
            self.end("fail")
        elif k in ("c", "d") and self.run:
            key = "crushes" if k == "c" else "drops"
            self.run[key] += 1
            print(f"  {key[:-1] if k == 'd' else 'crush'} #{self.run[key]} noted")
        elif k == "x":
            self.discard()
        elif k == "q":
            if self.run:
                print("A trial is running: end it (space / f) or throw it away (x) first.")
                return
            raise KeyboardInterrupt

    def start(self):
        if not self.last_metrics or time.monotonic() - self.last_metrics[0] > 1.0:
            print("No /touch/metrics: is the teleop launch running?")
            return
        cond, exp = self.condition_now(), self.expected()
        if cond == 0:
            print("WARNING: the Touch window is on custom settings, not C1-C4 (press F1-F4). Recording anyway.")
        elif exp and cond != exp:
            print(f"WARNING: the window is on C{cond}, the plan says C{exp}. Recording as C{cond}.")
        self.run = {"cond": cond, "exp": exp or "", "t0": time.monotonic(), "started": time.strftime("%H:%M:%S"),
                    "samples": [], "crushes": 0, "drops": 0}
        print(f"  trial running ({CONDITIONS.get(cond, 'custom')})...  [space] success  [f] fail  "
              "[c] crushed  [d] dropped  [x] throw away")

    def end(self, result):
        r, self.run = self.run, None
        s = r["samples"]
        run_id = len(self.trials) + 1
        for row in s:
            vals = row[1:9] + row[10:]  # condition (index 9) is already a column
            self.samples_csv.writerow([run_id, self.p, r["cond"], f"{row[0]:.3f}"] + [f"{v:.5g}" for v in vals])
        self.samples_file.flush()

        real_h = [row[4] for row in s]
        clear = [row[10] for row in s if row[10] > -0.5]  # -1 = no obstacle
        engaged = sum(1 for row in s if row[2] > 0.5)
        dt = (s[-1][0] - s[0][0]) / max(1, len(s) - 1) if len(s) > 1 else 0.0
        hits, below = 0, False
        for h in real_h:  # separate times the real tip went down to the table
            if h < -self.table_gap and not below:
                hits += 1
            below = h < -self.table_gap
        entries, inside = 0, False
        for c in clear:  # separate times the arm went inside an obstacle's margin
            if c < 0 and not inside:
                entries += 1
            inside = c < 0
        grip = [abs(row[11 + 6 + 5]) for row in s if row[11 + 6 + 5] == row[11 + 6 + 5]]  # gripper load, NaN skipped
        g = grip_summary(s, dt)
        t = {"run": run_id, "participant": self.p, "condition": r["cond"],
             "trial": self.kept(r["cond"]) + 1, "result": result, "started": r["started"],
             "duration_s": round(time.monotonic() - r["t0"], 2), "engaged_s": round(engaged * dt, 2),
             "penetration_mm": round(max(0.0, -min(real_h)) * 1000, 1) if real_h else "",
             "table_hits": hits, "min_clearance_mm": round(min(clear) * 1000, 1) if clear else "",
             "margin_entries": entries, "peak_force_N": round(max((row[5] for row in s), default=0.0), 2),
             "max_grip_load": round(max(grip), 3) if grip else "", "expected_condition": r["exp"],
             **g, "crushes": r["crushes"], "drops": r["drops"]}
        self.trials.append(t)
        self.save_trials()
        print(f"  {result.upper():4s} C{t['condition']} trial {t['trial']}: {t['duration_s']} s, "
              f"penetration {t['penetration_mm']} mm, table hits {hits}, "
              f"clearance {t['min_clearance_mm'] if clear else '-'} mm, peak force {t['peak_force_N']} N")
        if g["grip_contacts"] != "":
            print(f"       grip: grasp at {g['grasp_time_s']} s, {g['grip_contacts']} contacts, held "
                  f"{g['grip_contact_s']} s, squeeze max {g['max_grip_d_cm']} cm, load while holding "
                  f"{g['mean_grip_load_contact']}, crushes {r['crushes']}, drops {r['drops']}")
        if self.order and result in ("ok", "fail") and r["cond"] in self.order                 and self.kept(r["cond"]) == self.per_condition:  # this trial completed the condition
            print(f"\nC{r['cond']} done: NASA-TLX now, then a break (check the servo temps).")
        self.prompt()

    def discard(self):
        if self.run:
            self.run = None
            print("  trial thrown away.")
        elif self.trials and self.trials[-1]["result"] != "discarded":
            self.trials[-1]["result"] = "discarded"
            self.save_trials()
            print(f"  last trial (run {self.trials[-1]['run']}) marked discarded.")
        else:
            print("  nothing to throw away.")
        self.prompt()

    def save_trials(self):
        with open(self.trials_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=TRIAL_FIELDS)
            w.writeheader()
            w.writerows(self.trials)

    def close(self):
        self.samples_file.close()


def main():
    ap = argparse.ArgumentParser(description="Record study trials (space = start/stop).")
    ap.add_argument("--participant", "-p", required=True, help="ID only, e.g. P03 (no names)")
    ap.add_argument("--order", default="", help="condition order for this participant, e.g. C2,C4,C1,C3")
    ap.add_argument("--trials", type=int, default=10, help="trials per condition")
    ap.add_argument("--out", default="~/so101_study", help="data folder (keep it outside the repo)")
    ap.add_argument("--table-gap-mm", type=float, default=5.0, help="wall height above the table (tray: 5 mm)")
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])
    sys.stdout.reconfigure(line_buffering=True)

    rclpy.init()
    node = TrialLogger(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.run:
            print("Quit during a trial: it was not saved.")
        node.close()
        print(f"Saved: {node.trials_path}")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
