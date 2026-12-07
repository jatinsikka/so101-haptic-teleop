# ros2_ws: haptic teleop of the SO-101 (ROS 2 Jazzy, native Windows)

The Geomagic Touch drives a real SO-101 arm, with a virtual fixture (a plane above the table) after
**Bloom et al., IEEE ToH 2026**: **OFF** (no fixture), **IMPEDANCE** (spring wall) or **CBF** (control barrier
function: the arm slows down before the wall; you feel how hard it brakes), plus a "rubber band" tracking force.
Obstacles on the table are barriers too (the whole arm), and the Hapkit drives the gripper with grip-force feedback.

**New PC?** Follow [SETUP.md](SETUP.md) once (ROS 2, Visual Studio, CHAI3D, Touch drivers), then `.\check_setup.ps1`.
**Demo?** [Demo day](#demo-day) is all you need.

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
| `F1` | **C1 unassisted** | drive the gripper down, then into the candle | nothing stops the arm: it can hit the tray and the candle |
| `F2` | **C2 boundary, no force** | the same moves | the arm stops ~0.5 cm above the tray and ~1 cm from each object, but you feel nothing: your hand drifts away from the arm |
| `F3` | **C3 boundary + force** | the same, then slide along the candle | the same stops, and now you **feel** the barrier push back before contact (harder the faster you come in); the gripper slides around the candle |
| `F4` | **C4 full system** | pick up the firm object with the Hapkit | all of C3 **plus grip feedback**: the handle stops (with a tap) when the jaws close on the object; squeezing harder grips firmer |

Grip feedback is **only in C4** (F1-F3: the handle never pushes back), so going C3 -> C4 shows what it adds.
Grasp a **firm** object (hard cup, block): a paper cup gives under the jaws before the gripper stalls, so the
contact comes late. In C3/C4, reach over the bowl and lower the wrist: the forearm and gripper stop above it too.

Extras: `c` cycles the wall modes OFF / IMPEDANCE / CBF ([the paper's result](#paper-demo-wall-modes)).
The leader arm shows the same barriers without haptics: `ros2 launch so101_teleop leader_teleop.launch.py move:=true obstacles:=static`.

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
                 ▲  │        /leader/engaged      ─►                                         │
                 │  └─ /touch/metrics ─► wall_metrics (CSV)                                  │
                 └─────────────────────────── /follower/joint_states ◄────────────────────────┘
```

- **touch_node:** stylus → arm target (tracking + CBF filter + IK) → forces at the stylus.
- **teleop:** forwards the target only while button 1 is held; refuses to start > 0.3 rad from the real arm; speed-limited.
- **driver:** the only program on the serial port. 100 Hz. Publishes servo temperatures (shown live in the
  Touch window); warns at 48 °C, stops at 55 °C.
- **wall_metrics:** measures how the real arm meets the wall (overshoot, sag, approach speed, table hits).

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

**Leader arm:** joint to joint, smoothed (8 Hz), through a **joint-space CBF** (paper eq. 22,
`so101_teleop/cbf.py`): the wall, camera obstacles (gripper *and* forearm) and joint limits. No forces: the
leader can't push back, so this is the "safety filter without haptics" condition. `cbf:=false` turns it off.
The follower takes over once the leader matches its pose within 0.3 rad on every joint: start with both folded.
The CHAI3D window opens in viewer mode (no Touch needed): ghost = the leader in your hand, solid = the real arm, so you
see the two drift apart when the CBF holds the arm back. `gui:=false` = no window.

Stylus: button 1 = drive (hold). Gripper: the Hapkit handle (`hapkit_bridge`, COM6, read-only; left stop = closed,
push it there once after launch). When the gripper closes on something, the handle stops there (a wall + a tap,
James's `poc/contact_wall.py`); off in C1-C3, `grip_feedback:=on|off` to force it. Proportional grip: squeezing
the handle past the contact point grips firmer (goal 50 -> 200 ticks ahead of the gripper over 2 cm) and the
handle pushes back harder in the same proportion, so what you feel tracks the real grip force
(`grip_mode:=fixed` = always the light 50-tick grip). C1-C3 grip the same way, just without feeling it. `gripper:=button` = Touch button 2 toggles instead, `gripper:=hold` = gripper stays.
Keys in the window: `F1`–`F4` study condition C1–C4, `c` mode, `f` filter always, `h` rubber band, `o` camera obstacles, `v` contact click, `p` park the arm (before Ctrl+C), `↑↓` K, `←→` α, `1`–`5` K/α, `q` quit
([full list](src/touch_driver/README.md#run)).
On Ctrl+C the follower keeps holding its pose. Servo gains stay in the servos until the next launch or power-off.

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
ros2 run so101_teleop wall_metrics    # second terminal; Ctrl+C = summary. table_gap_mm defaults to 15 (wall 1.5 cm up)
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
