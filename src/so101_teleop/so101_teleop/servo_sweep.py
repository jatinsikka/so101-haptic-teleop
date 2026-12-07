"""servo_sweep -- find the fastest servo settings that still stop clean. THIS MOVES THE ARM.

    ros2 run so101_teleop servo_sweep               # one setting for all servos (~5 min, --quick ~2)
    ros2 run so101_teleop servo_sweep --per-joint   # each joint on its own, then compared (~8 min, --quick ~4)

The teleop launch must be STOPPED: this needs COM3 to itself.

Every trial plays a teleop-like move out and back. The command is shaped exactly like touch_node shapes it
(speed limit + braking), sent at 100 Hz, and the real arm is recorded. Per trial:
  arrive     time from the move starting to the arm sitting still       [ms]
  lag        how far behind the command the arm runs while moving       [ms]
  overshoot  how far it swings past where it finally stops              [deg]
  settle     time from the command stopping to the arm being still      [ms]
  jitter     peak-to-peak wobble while holding                          [deg]
  sag        how far the resting arm sits from its goal (gravity)       [deg]

All servos:  1. P x D   2. servo accel (braking follows it)   3. arm speed.
Per joint:   pan, lift, elbow, wrist one at a time (single-joint moves, the rest on the default):
             P x D, then accel. Then the combined move: per-joint gains vs the default for all.
It pauses to cool at 45 C and stops at 48 C. On the end, an error or Ctrl+C it holds the pose and puts
the normal profile back. Prints a table, saves a CSV and the result.
"""

import argparse
import csv
import math
import sys
import time

import numpy as np

from so101_teleop.arm import Arm, JOINTS, LIMITS, WARN_TEMP_C, fine_timers
from so101_teleop.profiles import PROFILES

DT = 0.01                      # 100 Hz, like the driver
STEP = 2 * math.pi / 4096      # 1 servo step in rad
MOVING = [0, 1, 2]             # pan, lift, elbow: the combined move
STILL_TOL = math.radians(0.5)  # "still" = within 0.5 deg of where it ends up
HOLD_S = 1.0                   # recorded after each stop
NORMAL = {k: PROFILES["normal"][k] for k in ("p_gain", "d_gain", "accel", "speed", "torque_limit")}
DEFAULT = (NORMAL["p_gain"], NORMAL["d_gain"], NORMAL["accel"])
SOLO_AMP = {0: 0.6, 1: 0.4, 2: 0.5, 3: 0.6}  # single-joint move sizes [rad]


def brake_for(accel):
    """touch_node's braking limit for a servo accel: 80 % of what the servo can do (as in profiles.pick)."""
    return 0.8 * accel * 100 * STEP


def servo_speed_for(v):
    """GOAL_SPEED register a bit above the arm speed, so the servo's own cap never cuts in."""
    return min(4000, int(v * 1.25 / STEP))


class Ticker:
    def __init__(self):
        self.t = time.perf_counter()

    def wait(self):
        self.t += DT
        now = time.perf_counter()
        if now > self.t + DT:  # fell behind (USB hiccup): don't burst to catch up
            self.t = now
        while (left := self.t - time.perf_counter()) > 0:
            time.sleep(left if left > 0.002 else 0)


def play(arm, base, goal, v_max, a_max, moving):
    """Command base -> goal like touch_node (accel_limited_step), then hold HOLD_S. Returns the record."""
    cmd, vel = base.copy(), np.zeros(6)
    t_list, c_list, q_list = [], [], []
    t_stop, tk = None, Ticker()
    t0 = tk.t
    while True:
        d = goal - cmd
        v_want = np.sign(d) * np.minimum(np.minimum(v_max, np.sqrt(2 * a_max * np.abs(d))), np.abs(d) / DT)
        vel += np.clip(v_want - vel, -a_max * DT, a_max * DT)
        cmd += vel * DT
        done = (np.abs(goal - cmd) < 1e-4) & (np.abs(vel) < a_max * DT)
        cmd[done], vel[done] = goal[done], 0.0
        arm.send_targets(cmd)
        q, _, _ = arm.read_state()
        t = time.perf_counter() - t0
        t_list.append(t), c_list.append(cmd[moving].copy()), q_list.append(q[moving].copy())
        if t_stop is None and done.all():
            t_stop = t
        if (t_stop is not None and t - t_stop >= HOLD_S) or t > 10:
            break
        tk.wait()
    return np.array(t_list), np.array(c_list), np.array(q_list), t_stop if t_stop is not None else t


def measure(rec, base, goal, moving):
    t, cmd, q, t_stop = rec
    # lag: the time shift that best lines the arm up with the command while moving
    k = np.flatnonzero(t < t_stop)
    lag = 0
    if len(k) > 5:
        errs = [np.sum((q[k[k + s < len(t)] + s] - cmd[k[k + s < len(t)]]) ** 2) for s in range(31)]
        lag = int(np.argmin(errs)) * DT * 1000
    post, tail = t >= t_stop, t >= t[-1] - 0.4
    final = q[tail].mean(axis=0)
    away = np.abs(q[post] - final).max(axis=1) > STILL_TOL
    settle = (t[post][np.flatnonzero(away)[-1]] - t_stop + DT) * 1000 if away.any() else 0.0
    direction = np.sign(goal[moving] - base[moving])
    over = max(0.0, ((q[post] - final) * direction).max())
    jitter = (q[tail].max(axis=0) - q[tail].min(axis=0)).max()
    sag = np.abs(final - goal[moving]).max()
    peak = np.abs(np.diff(cmd, axis=0)).max() / DT if len(t) > 1 else 0.0
    return dict(arrive=t_stop * 1000 + settle, lag=lag, settle=settle, over=math.degrees(over),
                jitter=math.degrees(jitter), sag=math.degrees(sag), peak=peak)


class Sweep:
    def __init__(self, arm, base, jitter_limit):
        self.arm, self.base, self.jit_lim = arm, base, jitter_limit
        self.rows = []

    def cool(self):
        """Stop at 48 C. At 45 C pause until 40 C, so it doesn't heat straight back up."""
        temps = self.arm.temperatures()
        while True:
            if max(temps) >= WARN_TEMP_C:
                raise RuntimeError(f"too hot: {hot(temps)}. Stopping.")
            if max(temps) < 45:
                return
            print(f"   warm: {hot(temps)}. Cooling to 40 C while holding...", flush=True)
            while 40 < max(temps := self.arm.temperatures()) < WARN_TEMP_C:
                time.sleep(10)

    def trial(self, stage, out, moving, v, gains, label=None):
        """gains: {joint: (P, D, accel)} written before the move; joints not listed keep what they have."""
        self.cool()
        for j, (p, d, acc) in gains.items():
            self.arm.configure(p_gain=p, d_gain=d, accel=acc, speed=servo_speed_for(v), joints=[j])
        time.sleep(0.3)
        a = min(brake_for(gains[j][2]) for j in moving)  # one braking limit, like touch_node
        m1 = measure(play(self.arm, self.base, out, v, a, moving), self.base, out, moving)
        time.sleep(0.2)
        m2 = measure(play(self.arm, out, self.base, v, a, moving), out, self.base, moving)
        p, d, acc = gains[moving[0]]
        if label is None:
            label = f"P{p:3d} D{d:3d} acc{acc:4d}"
        r = dict(stage=stage, joints="+".join(JOINTS[j] for j in moving), gains=label.strip(), p=p, d=d, accel=acc,
                 speed=v, brake=round(a, 1),
                 arrive=(m1["arrive"] + m2["arrive"]) / 2, peak=round(max(m1["peak"], m2["peak"]), 2),
                 lag=(m1["lag"] + m2["lag"]) / 2, settle=(m1["settle"] + m2["settle"]) / 2,
                 over=max(m1["over"], m2["over"]), jitter=max(m1["jitter"], m2["jitter"]),
                 sag=max(m1["sag"], m2["sag"]))
        r["clean"] = r["over"] <= 1.0 and r["jitter"] <= self.jit_lim
        # lower = better: time to get there and lag in ms, plus penalties for swinging, wobbling and sagging
        r["cost"] = (r["arrive"] + r["lag"] + 150 * max(0.0, r["over"] - 0.5)
                     + 300 * max(0.0, r["jitter"] - self.jit_lim) + 20 * r["sag"])
        self.rows.append(r)
        print(f"  {stage:6s} {label} {v:3.1f}rad/s | arrive {r['arrive']:4.0f} ms  "
              f"lag {r['lag']:3.0f} ms  over {r['over']:4.1f} deg  settle {r['settle']:4.0f} ms  "
              f"jitter {r['jitter']:4.2f} deg  sag {r['sag']:4.1f} deg | cost {r['cost']:5.0f}"
              f"{'' if r['clean'] else '  <- shakes'}", flush=True)
        time.sleep(0.2)
        return r

    def pd_then_accel(self, out, moving, Ps, Ds, gains_for):
        """P x D at accel 160, repeat the best 3, then accel. gains_for(p, d, acc) -> gains dict."""
        rows = [self.trial("PxD", out, moving, 3.0, gains_for(p, d, 160)) for p in Ps for d in Ds]
        top = sorted(rows, key=lambda r: (not r["clean"], r["cost"]))[:3]
        print("  again for the best 3, to rule out a lucky run:")
        for r in top:
            r2 = self.trial("repeat", out, moving, 3.0, gains_for(r["p"], r["d"], 160))
            r["cost"] = (r["cost"] + r2["cost"]) / 2
            r["clean"] = r["clean"] and r2["clean"]
        b = best(top)
        rows = [self.trial("accel", out, moving, 3.0, gains_for(b["p"], b["d"], acc)) for acc in (120, 160, 200, 254)]
        return b["p"], b["d"], best(rows)["accel"]

    def speeds(self, out, moving, gains, amp, label=None):
        """The same move at rising arm speeds, skipping speeds a move this short can't reach."""
        reach = math.sqrt(min(brake_for(gains[j][2]) for j in moving) * amp)  # half speeding up, half braking
        rows = []
        for v in (2.5, 3.0, 3.5, 4.0):
            if v > reach + 0.25 and rows:
                print(f"  {v} rad/s skipped: a {amp} rad move peaks at {reach:.1f} rad/s (try a bigger --amp)")
                continue
            rows.append(self.trial("speed", out, moving, v, gains, label))
        return rows


def hot(temps):
    return ", ".join(f"{JOINTS[i]} {t} C" for i, t in enumerate(temps) if t >= 40) or f"max {max(temps)} C"


def save(rows):
    if not rows:
        return
    name = f"servo_sweep_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    with open(name, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} trials saved to {name}")


def best(rows):
    clean = [r for r in rows if r["clean"]]
    return min(clean or rows, key=lambda r: r["cost"])


def make_out(base, joints, amps, dirs):
    """Goal pose for a move of `amps` on `joints`; a joint whose move would reach a limit goes the other way."""
    out = base.copy()
    lo, hi = LIMITS[:, 0] + 0.1, LIMITS[:, 1] - 0.1
    for j, amp, sign in zip(joints, amps, dirs):
        step = amp * sign
        if not lo[j] <= base[j] + step <= hi[j]:
            step = -step
        if not lo[j] <= base[j] + step <= hi[j]:
            raise RuntimeError(f"{JOINTS[j]} is at {base[j]:+.2f} rad, too close to its limits "
                               f"[{LIMITS[j, 0]:+.2f}, {LIMITS[j, 1]:+.2f}] for a {abs(step):.2f} rad move. "
                               f"Move it toward the middle, or lower --amp")
        out[j] = base[j] + step
    return out


def main():
    ap = argparse.ArgumentParser(description="Servo gain sweep for the SO-101 follower. MOVES THE ARM.")
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--amp", type=float, default=0.40, help="combined move size per joint [rad] (pan gets 1.3x)")
    ap.add_argument("--dirs", default="1,-1,1", help="combined move direction for pan,lift,elbow (e.g. 1,1,-1)")
    ap.add_argument("--quick", action="store_true", help="fewer P/D combos")
    ap.add_argument("--per-joint", action="store_true", help="tune pan, lift, elbow and wrist separately")
    ap.add_argument("--joints", default="pan,lift,elbow,wrist", help="with --per-joint: which ones (e.g. elbow,wrist)")
    args = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)  # under ros2 run the output can sit in a buffer, prompts unseen
    fine_timers()
    print(f"Connecting to {args.port}...")

    arm = Arm(args.port, can_move=True)
    touched, sw = False, None
    try:
        volts = arm.voltage()
        if volts < 9:
            raise RuntimeError(f"{args.port} reads {volts:.1f} V: that's the leader arm, or the 12 V supply is off")
        temps = arm.temperatures()
        if max(temps) >= 45:
            raise RuntimeError(f"servos already warm ({hot(temps)}). Let them cool below 40 C first: "
                               f"park the arm folded, or release it (supported) so nothing holds it up")
        print(__doc__.split("\n\n")[3])
        input("\nTeleop launch stopped? Arm RAISED, mid-workspace, nothing within 25 cm?\n"
              "Enter = slow preview of the moves, Ctrl+C = quit ")
        touched = True
        arm.configure(**NORMAL)
        base = arm.hold_here()
        dirs = [float(s) for s in args.dirs.split(",")]
        combined = make_out(base, MOVING, [1.3 * args.amp, args.amp, args.amp], dirs)
        pick = [{"pan": 0, "lift": 1, "elbow": 2, "wrist": 3}[n.strip()] for n in args.joints.split(",")]
        solo = {j: make_out(base, [j], [SOLO_AMP[j]], [1]) for j in pick} if args.per_joint else {}
        print("start  " + "  ".join(f"{JOINTS[j]} {base[j]:+.2f}" for j in range(4)) + " rad")
        print("move   " + "  ".join(f"{JOINTS[j]} {combined[j] - base[j]:+.2f}" for j in MOVING) + " rad (all together)")
        for j, out in solo.items():
            print(f"       {JOINTS[j]} {out[j] - base[j]:+.2f} rad alone")

        for out, moving in [(combined, MOVING)] + [(out, [j]) for j, out in solo.items()]:
            play(arm, base, out, 0.4, 2.0, moving), play(arm, out, base, 0.4, 2.0, moving)
        if input("Those are the moves the trials make, just faster. Safe? [y/N] ").strip().lower() != "y":
            print("Stopped. Try another start pose, --dirs (e.g. 1,1,-1) or a smaller --amp.")
            return

        # jitter of the arm just holding, with the normal profile: the floor for "no wobble"
        q = []
        for _ in range(100):
            q.append(arm.read_state()[0][:4])
            time.sleep(DT)
        q = np.array(q)
        floor = math.degrees((q.max(axis=0) - q.min(axis=0)).max())
        sw = Sweep(arm, base, jitter_limit=max(0.3, floor + 0.15))
        print(f"\nHolding jitter {floor:.2f} deg  ->  'shakes' = overshoot > 1 deg or jitter > {sw.jit_lim:.2f} deg")

        if args.per_joint:
            Ps, Ds = ([20, 24, 28], [8, 16, 24]) if args.quick else ([16, 20, 24, 28, 32], [0, 8, 16, 24])
            found = {}
            for j, out in solo.items():
                print(f"\n{JOINTS[j]} alone: P x D (accel 160, 3 rad/s), then accel. The other joints on the default")
                arm.configure(**NORMAL)
                found[j] = sw.pd_then_accel(out, [j], Ps, Ds, lambda p, d, acc, j=j: {j: (p, d, acc)})
            arm.configure(**NORMAL)

            everyone = {j: DEFAULT for j in range(6)}
            per_joint = {**everyone, **found}
            print(f"\nCombined move: the default for all (P{DEFAULT[0]} D{DEFAULT[1]} acc{DEFAULT[2]}) vs per-joint")
            uni = sw.speeds(combined, MOVING, everyone, args.amp, "default    ")
            per = sw.speeds(combined, MOVING, per_joint, args.amp, "per-joint  ")
            arm.configure(**NORMAL)

            print("\nPer-joint result:")
            for j, (p, d, acc) in found.items():
                print(f"  {JOINTS[j]:13s} P {p:2d}  D {d:2d}  accel {acc:3d}")
            cu = np.mean([r["cost"] for r in uni])
            cp = np.mean([r["cost"] for r in per])
            clean = all(r["clean"] for r in per)
            print(f"Combined move, mean cost: default {cu:.0f}, per-joint {cp:.0f} "
                  f"({'clean at every speed' if clean else 'shakes at some speed'}). "
                  f"{'Per-joint is worth it' if cp < cu - 30 and clean else 'Per-joint is not clearly better'}.")
        else:
            Ps, Ds = ([20, 24, 28], [8, 16, 24]) if args.quick else ([20, 24, 28, 32], [8, 16, 24, 32])
            everyone = lambda p, d, acc: {j: (p, d, acc) for j in range(6)}
            print("\nAll servos together: P x D (accel 160, 3 rad/s), then accel")
            P, D, ACC = sw.pd_then_accel(combined, MOVING, Ps, Ds, everyone)
            print(f"\nArm speed  (P {P}, D {D}, accel {ACC})")
            s3 = sw.speeds(combined, MOVING, everyone(P, D, ACC), args.amp)
            ok = [r for r in s3 if r["clean"]]
            V = max(ok, key=lambda r: r["speed"])["speed"] if ok else 2.5
            brake = round(brake_for(ACC), 1)
            print(f"\nBest: servo P {P}, D {D}, accel {ACC}; arm speed {V} rad/s (brakes at {brake} rad/s^2)"
                  f"{'' if ok else '  -- nothing was clean at any speed, 2.5 is a fallback'}")
            print("Launch with:")
            print(f"  ros2 launch so101_teleop touch_teleop.launch.py move:=true enable_force:=true "
                  f"arm_speed:={V} brake:={brake} p_gain:={P} d_gain:={D} accel:={ACC}")
    except KeyboardInterrupt:
        print("\nStopped.")
    except RuntimeError as e:
        print(f"\n{e}")
    finally:
        save(sw.rows if sw else [])
        if touched:
            arm.configure(**NORMAL)
            arm.hold_here()
            print("Holding the pose with the normal profile.")
        arm.close()


if __name__ == "__main__":
    main()
