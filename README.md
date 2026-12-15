# SO-101 Haptic Teleoperation

Force feedback for a low-cost robot arm, without force sensors. A **Geomagic Touch** drives an
[SO-101](https://github.com/TheRobotStudio/SO-ARM100) arm and a **Hapkit** drives its gripper:

- **Boundaries you can feel.** A control barrier function (CBF) safety filter keeps a model of the *whole* arm
  away from the table and the objects on it, and the Touch renders the filter's correction as force
  (after Bloom et al., IEEE ToH 2026).
- **Grip you can feel.** Contact is detected from the gripper servo's own position telemetry, and the Hapkit
  renders it as a wall with a short tap at impact. Squeeze past it and the grip gets firmer.
- **Obstacles measured with the arm itself.** Touch the tip to each object a few times; a circle fit places it to
  ~2-3 mm.

ROS 2 Jazzy on native Windows, CHAI3D for the Touch, 1 kHz haptics, 100 Hz servo bus.

| Operator station: Hapkit (gripper) and Touch (arm) | The follower in the study task |
|---|---|
| ![Hapkit and Geomagic Touch](analysis/figures/photos/operator_station.jpg) | ![SO-101 at the candlestick](analysis/figures/photos/workspace.jpg) |

## Results

In a four-person pilot study ([details](#the-user-study)), operators moved a stack of paper cups around an
obstacle in four conditions:
- With the constraint, observed collisions fell from 0.38 to 0.09 per trial, and the modeled arm reached an obstacle in 2 of 94 trials (vs 19 of 31 without it), with no longer completion times on average.
- Grip feedback lowered grip force and cut crushed or dropped cups from 0.51 to 0.13 per trial for the three participants who received it.
- Boundary force did not shorten completion time.

With four participants these are directions, not significant differences. The data, analysis scripts and figure
code are in [analysis/](analysis/README.md).

> J. Belanger, J. Sikka, and A. Majewicz Fey, "Whole-Arm Boundary Constraints and Servo-Telemetry Grip Feedback for
> Haptic Teleoperation of a Low-Cost Arm," ME 384R final report, The University of Texas at Austin, Fall 2026.

The code used in the study is tagged
[`study-2026-12-13`](https://github.com/jatinsikka/so101-haptic-teleop/tree/study-2026-12-13).

## Contents

[Demo day](#demo-day) · [The user study](#the-user-study) · [Analysis](analysis/README.md) · [Packages](#packages) · [Architecture](#architecture) ·
[Run](#run) · [Paper demo](#paper-demo-wall-modes) · [Measure it](#measure-it) · [Debugging](#debugging) · [Team](#team)

**New PC?** Follow [SETUP.md](SETUP.md) once (ROS 2, Visual Studio, CHAI3D, Touch drivers), then `.\check_setup.ps1`.

## Demo day

### 1. Update and build (laptop already set up with SETUP.md)

```powershell
cd C:\haptics\ros2_ws                  # wherever the repo is
. .\ros2_env.ps1                       # every new terminal
git pull
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 2. Plug in and find the ports

Plug in the SO-101 arm (USB + its 12 V supply), the Geomagic Touch and the Hapkit (USB). Close Touch Smart Setup.

```powershell
ros2 run so101_teleop find_ports
```

| device | shows up as | launch option |
|---|---|---|
| SO-101 arm | `SO-101 FOLLOWER (12 V)` | `port:=COMx` (default COM3) |
| Hapkit | the port it can't identify (an Arduino) | `hapkit_port:=COMy` (default COM6) |
| Touch | `Geomagic Touch` | nothing to set |

### 3. Set the table

Tray in front of the arm, objects on their **tape marks**: bowl on the arm's left, candle in the middle, big
tupperware on its right. Their measured positions ship in the repo
([demo_obstacles.yaml](src/so101_perception/config/demo_obstacles.yaml), arm frame), so they are only right if the
objects sit where they were measured, relative to the arm's base.
**Moved anything?** Re-measure in 2 minutes: [Re-measure the objects](#re-measure-the-objects).

### 4. Launch

```powershell
ros2 launch so101_teleop touch_teleop.launch.py move:=true enable_force:=true obstacles:=static port:=COMx hapkit_port:=COMy
```

Before driving, check:
- the terminal: `static_obstacles` lists **4 obstacles** (bowl, candle base, candle body, tupperware);
- the window: orange cylinders on the real objects, the wall plane just above the tray, servo temps top right;
- push the **Hapkit handle to its left stop once** (left = closed).

**Drive:** hold stylus **button 1** (release = the arm holds still; press again to re-grip anywhere).
The Hapkit handle opens and closes the gripper.
**Stop:** release button 1, press **`p`** (the arm walks to its rest pose; wait for "parked"), then **Ctrl+C**.

### 5. Run of show (~5 min): the four study conditions, one key each

Press the key with button 1 released. The top line of the window names the condition.

| key | condition | do | what they see |
|---|---|---|---|
| `F1` | **C1 Unassisted** | drive the gripper down, then into the candle | nothing stops the arm: it can hit the tray and the candle |
| `F2` | **C2 Constraint** (no force) | the same moves | the arm stops ~0.5 cm above the tray and ~1 cm from each object, but you feel nothing: your hand drifts away from the arm |
| `F3` | **C3 Boundary feedback** | the same, then slide along the candle | the same stops, and now you **feel** the barrier push back before contact (harder the faster you come in); the gripper slides around the candle |
| `F4` | **C4 Full system** | pick up the firm object with the Hapkit | all of C3 **plus grip feedback**: the handle stops (with a tap) when the jaws close on the object; squeezing harder grips firmer |

Grip feedback is **only in C4** (F1-F3: the handle never pushes back), so going C3 -> C4 shows what it adds.
Grasp a **firm** object (hard cup, block): a paper cup gives under the jaws before the gripper stalls, so the
contact comes late. In C3/C4, reach over the bowl and lower the wrist: the forearm and gripper stop above it too.

Extras: `c` cycles the wall modes OFF / IMPEDANCE / CBF ([the paper's result](#paper-demo-wall-modes)).
The leader arm shows the same barriers: `ros2 launch so101_teleop leader_teleop.launch.py move:=true obstacles:=static`
(add `leader_feedback:=true` and the leader pushes back; not yet tested with users).

### 6. If something goes wrong

| symptom | fix |
|---|---|
| the arm stops following, the Touch still says ENGAGED | release button 1; the terminal says `OVERHEAT` (let it cool, relaunch) or `not moving` (press button 1 again) |
| no obstacles in the window | `obstacles:=static` missing, or `static_obstacles` died: scroll up for its error |
| the jaws touch an object | it moved since it was measured: [re-measure](#re-measure-the-objects) |
| `cannot open COMx` | wrong port, or an old launch still holds it (Ctrl+C it or close its terminal) |
| all servos `NO REPLY` | the arm's 12 V supply is off, or the bus cable is loose |
| `no haptic device found` | Touch unplugged, or Touch Smart Setup still open |
| the Hapkit does nothing | wrong `hapkit_port`; when right, the bridge logs `Hapkit on COMy` and the firmware `m4.1` |
| `Permission denied` while building | a launch is still running: stop it first |

### Re-measure the objects

The arm's own tip measures them, so the barriers match the arm to ~2-3 mm (the camera was 3-5 cm off).

1. **Hold the arm**, unplug its 12 V for 3 s, plug it back in: the servos come back limp.
2. Terminal 1, the driver read-only (it never moves the arm):
   `ros2 run so101_teleop so101_driver --ros-args -r __ns:=/follower -p port:=COMx`
3. Terminal 2: `ros2 run so101_perception touch_measure`
4. Guide the arm by hand: rest the **jaw tip** (gripper closed) lightly against an object's **side**, hold ~1 s,
   pull 2 cm away, next spot. **3+ spots per object, spread around it.** Not the top. The candle: its thin body.
5. Each touch prints that object's centre; from 3 touches on, it saves to `~/so101_demo/obstacles.yaml`, which
   `obstacles:=static` uses instead of the repo's layout. Ctrl+C both when done, then launch (step 4).

Object sizes (diameter, height in cm, tray included) are in
[demo_objects.yaml](src/so101_perception/config/demo_objects.yaml): edit them there for new objects.

## The user study

How the sessions in the report were run (Dec 13, 2026, four participants, code tag `study-2026-12-13`).

**Setup.** The layout of [Demo day](#demo-day) steps 2-3: bowl, candlestick and container on the tray, at the
touch-measured positions ([demo_obstacles.yaml](src/so101_perception/config/demo_obstacles.yaml)); the camera was
not used (3-5 cm calibration error). A stack of five paper cups stands upside down on the container's lid.

**Terminal 1**, the system (the default `stable` motion profile: joints limited to 2.5 rad/s; it overrides the
`max_joint_speed` in `touch.yaml`). The launch also starts the Hapkit bridge:
```powershell
ros2 launch so101_teleop touch_teleop.launch.py move:=true enable_force:=true obstacles:=static port:=COMx hapkit_port:=COMy
```
**Terminal 2**, the trial logger (one key per trial; files go to `~\so101_study\<ID>\`, never into the repo):
```powershell
ros2 run so101_teleop trial_logger --participant S1 --order C1,C2,C4,C3 --trials 8
```
`--order` is that participant's Williams sequence. Keys: `space` start / end a trial, `c` crushed, `d` dropped,
`f` failed, `x` discard. Set each condition with `F1`-`F4` in the Touch window (button 1 released); the logger
warns if the window is on another one.

**Session.** Practice in all four conditions in the order C4, C1, C2, C3; then for each condition of the sequence,
eight trials (grasp the stack, carry it around the candlestick, set it on the bowl, return to rest) and the
NASA-TLX form.

**Conditions** (Table II of the report). In all four, the Touch renders the reach-limit spring and damping, the
tracking force ("rubber band") is off, and the gripper runs the same way (contact detection and grip lead on).

| key | condition | CBF constraint | boundary force (Touch) | grip feedback (Hapkit) |
|---|---|---|---|---|
| `F1` | C1 Unassisted | | | |
| `F2` | C2 Constraint | yes | | |
| `F3` | C3 Boundary feedback | yes | yes | |
| `F4` | C4 Full system | yes | yes | yes |

**Glossary** (code → report).

| in the code | in the report |
|---|---|
| CBF filter, `filter_always`, wall / obstacle barriers | the constraint |
| CBF force, `D·(u* − u)` | boundary force |
| Hapkit wall + tap (`hapkit_bridge`, `contact_wall.py`) | grip feedback |
| `grip_lead`, lead ticks | grip lead (commanded grip force) |
| ghost arm, commanded target | commanded arm |
| `margin`, `gripper_radius` | margin, link half-width |
| rubber band | tracking force (off in the study) |
| `obstacles:=static`, `touch_measure` | the touch-measured obstacle layout |

## Packages

| package | what |
|---|---|
| `touch_driver` (C++) | Touch via CHAI3D at 1 kHz: IK, fixture modes (off / impedance / CBF), forces, 3D window. [README](src/touch_driver/README.md) |
| `so101_teleop` (Python) | servo bus (`arm.py`), follower driver, teleop, Hapkit gripper bridge, trial logger, wall metrics, tools |
| `so101_perception` (Python) | obstacles on the table (`/perception/obstacles`): measured by touch (`touch_measure` + `static_obstacles`) or live from an overhead RealSense. [README](src/so101_perception/README.md) |
| `so101_description` | SO-101 URDF + meshes |

## Architecture

```
Touch ─1 kHz─ touch_node ── /leader/joint_states ─► teleop ── /follower/joint_commands ─► driver ─► SO-101 (COM3)
               ▲  ▲  │       /leader/engaged      ─►   ▲                                      │
               │  │  └─ /touch/metrics ─► trial_logger, wall_metrics (CSV)                    │
               │  └──── /perception/obstacles ◄─ static_obstacles (or the camera)             │
               └─────────────────────────────── /follower/joint_states ◄──────────────────────┤
Hapkit (COM6) ◄─► hapkit_bridge ── /hapkit/gripper_cmd, /hapkit/grip_lead ─┘   gripper telemetry ┘
```

- **touch_node:** stylus → arm target (CBF filter + IK) → forces at the stylus. 1 kHz.
- **teleop:** forwards the target only while button 1 is held; refuses to start > 0.3 rad from the real arm;
  speed-limited.
- **driver:** the only program on the serial port. 100 Hz. Publishes servo temperatures (shown live in the
  Touch window); warns at 48 °C, stops if a servo stays at 55 °C for 5 s.
- **hapkit_bridge:** handle → gripper; detects contact from the gripper's motion and sends the Hapkit a wall,
  which its Arduino renders at 1 kHz.
- **static_obstacles:** publishes the touch-measured object layout as cylinders.

## Run

```powershell
. .\ros2_env.ps1                                                       # every terminal
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release   # after every edit

ros2 launch so101_teleop touch_teleop.launch.py                                   # 1. read-only: arm never moves
ros2 launch so101_teleop touch_teleop.launch.py move:=true enable_force:=true     # 2. arm follows + forces
ros2 launch so101_teleop touch_teleop.launch.py move:=true enable_force:=true fast:=true wall_mode:=cbf
ros2 launch so101_teleop leader_teleop.launch.py move:=true          # SO-101 leader arm (COM5) instead of the Touch
ros2 run so101_teleop release COM3                                     # torque off. SUPPORT THE ARM, it drops.
```

| launch option | default | meaning |
|---|---|---|
| `move` | false | true = the real arm may move |
| `enable_force` | false | true = the Touch may push |
| `profile` | stable | `stable`: 2.5 rad/s, servo P 24 / D 24, accel 100, elbow + wrist P 28: calm, the old feel. `normal`: 3 rad/s, P 24 / D 16, accel 160 + per-joint lift/elbow/wrist (from `servo_sweep`): snappier, can wobble when reaching out. `fast`: 4 rad/s, P 28 / D 16, accel 254. The arm target brakes at 80 % of the servo accel (12 / 20 / 31 rad/s²). Servo D ≥ ~32 makes these servos buzz |
| `fast` | false | true = `profile:=fast` |
| `wall_mode` | impedance | start in `off`, `impedance` or `cbf` (key `c` cycles) |
| `p_gain`, `d_gain`, `accel`, `torque_limit` | profile | servo overrides, e.g. `p_gain:=20 accel:=120` |

**Controls**
- **Stylus button 1:** hold to drive. Release and the arm holds still; press again to re-grip anywhere.
- **Hapkit handle:** opens and closes the gripper (left stop = closed; push it there once after launch).
  `gripper:=button` uses Touch button 2 instead, `gripper:=hold` keeps the gripper still.
- **Keys in the window** (button released): `F1`–`F4` study condition C1–C4, `c` wall mode, `f` filter in every
  mode, `h` tracking force, `o` obstacles on/off, `v` contact click, `p` park the arm (before Ctrl+C),
  `↑↓` K, `←→` α, `1`–`5` K/α presets, `q` quit ([full list](src/touch_driver/README.md#run)).
- On Ctrl+C the arm keeps holding its pose. Servo gains stay in the servos until the next launch or power-off.

**Grip feedback.** When the gripper closes on something, the Hapkit handle stops there: a wall plus a short tap
(James's `poc/contact_wall.py`). Squeezing past the contact point grips firmer (the servo goal runs 50 → 200
ticks ahead of the gripper over 2 cm), and the handle pushes back harder in proportion, so what you feel tracks
the real grip. Off in C1–C3; `grip_feedback:=off` turns it off everywhere, `grip_mode:=fixed` keeps the light
50-tick grip.

**SO-101 leader arm** (`leader_teleop.launch.py`, leader on COM5) instead of the Touch:
- Joint to joint, smoothed at 8 Hz, through a **joint-space CBF** (`so101_teleop/cbf.py`, Bloom et al. eq. 22):
  the wall, the obstacles (gripper and forearm) and the joint limits. `cbf:=false` turns it off.
- By default the leader is limp: the follower stops at a boundary but you feel nothing.
- `leader_feedback:=true` makes the leader push back. A leader joint is pulled toward the follower while that
  follower joint is stuck, whether blocked by contact or held at a boundary by the CBF. It is a soft spring
  (servo P 8, capped at 15 % torque) that you can always overpower; free joints stay limp. Ported from the
  position-position teleop in our `so101_isaac` repo. **Feasibility only: not yet tested with users.**
- The follower takes over once the leader matches its pose within 0.3 rad on every joint: start with both folded.
- The CHAI3D window opens without a Touch: ghost = the leader, solid = the real arm. `gui:=false` = no window.

## Paper demo (wall modes)

The paper's three conditions, then its main result. Same quick downward move each time; press `c` (released) to switch.

1. **OFF** (grey wall): no fixture. The arm goes straight down and **hits the table**. You feel only the rubber band.
2. **IMPEDANCE** (red): you feel a spring once your hand passes the wall, but **the arm still overshoots** into the
   table. That's the paper's point: an impedance wall needs a violation before it can stop you.
3. **CBF** (blue): the arm **slows down before the wall and stops on it**. You feel damping *before* contact,
   stronger the faster you come in, because the filter is braking harder.
4. **K/α, live** (eq. 35): `4` (K/α 3) force before the wall, `2` (1) at the wall, `1` (0.5) only after you're past it.
   Then `↑↓` and `←→` change K and α separately: higher K = the arm follows more tightly; higher α = it may
   approach the wall faster.
5. **Obstacles**: add `obstacles:=static` (the measured demo layout, see [Demo day](#demo-day); or
   `obstacle_list:="x y r z_top; ..."` in m, arm frame) or `obstacles:=camera` (live RealSense; `s` in its window
   saves a snapshot) to the launch. CBF mode. Drive the gripper at an object: it stops ~1 cm short
   (`obstacles.margin`) and slides around it, and you feel it push you aside. Tilting the stylus can't swing the
   gripper in either: the tilt stops at the margin. Reach over a tall object and lower the wrist: the **forearm**
   stops above it too (whole-arm barriers; the info line names the nearest link). `o` turns them off.
6. *(Optional)* `f`: the CBF filter in every mode, which is how the paper ran its user study. OFF and IMPEDANCE now
   also stop at the wall; only the force differs.

## Measure it

```powershell
ros2 run so101_teleop wall_metrics    # second terminal; Ctrl+C = summary. table_gap_mm = wall height above the tray (5 mm)
```

Do the same quick downward move ~10× per setting (OFF, IMPEDANCE, then CBF at a few K/α), resting ~0.5 s at the
bottom. It prints one row per approach and a summary per setting (OFF / IMPEDANCE / CBF K.. a..), and saves two CSVs.

| column | meaning |
|---|---|
| overshoot | dynamic: real tip dips below where it then settles |
| sag | static: real arm sits below its command (gravity), the same in every mode |
| cmd min | lowest commanded height (≥ 0: the command never entered the wall) |
| table hits | real tip more than `table_gap_mm` below the wall |
| speed | real tip's fastest downward speed in the last 10 mm |

## Debugging

```powershell
ros2 topic hz /follower/joint_states ; ros2 topic echo /leader/engaged ; ros2 topic echo /touch/metrics
```

Windows quirks (Smart App Control, exit codes, `install\` vs `src\`) are in [PROGRESS.md](PROGRESS.md#gotchas).

## Team

James Belanger and Jatin Sikka, with Ann Majewicz Fey, for ME 384R Haptics and Teleoperated Systems,
The University of Texas at Austin, Fall 2026. Built on [LeRobot](https://github.com/huggingface/lerobot) and the
SO-101 arm, [CHAI3D](https://www.chai3d.org), and the [Hapkit](https://hapkit.stanford.edu).

Our code is under the [MIT License](LICENSE). The SO-101 model in `so101_description` keeps its original
Apache-2.0 license.
