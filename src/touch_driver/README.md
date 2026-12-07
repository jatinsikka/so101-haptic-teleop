# touch_driver: Geomagic Touch as the SO-101 leader (CHAI3D)

The stylus moves the SO-101's gripper; tilt bends the wrist, twist rolls it. A virtual fixture (a plane above the
table) is implemented after **Bloom et al., "Haptic virtual fixtures for telemanipulation using control barrier
functions", IEEE ToH 2026**, with the paper's three conditions: **OFF**, **IMPEDANCE** and **CBF**.

## Run

```powershell
colcon build --merge-install --packages-select touch_driver --cmake-args -DCMAKE_BUILD_TYPE=Release
ros2 launch touch_driver touch.launch.py                                      # read-only: zero force
ros2 launch touch_driver touch.launch.py enable_force:=true                   # forces on
ros2 launch touch_driver touch.launch.py enable_force:=true wall_mode:=cbf    # start in CBF (off / impedance / cbf)
install\lib\touch_driver\test_haptic_math.exe ; install\lib\touch_driver\test_kinematics.exe
```

Close Touch Smart Setup and the CHAI3D demos first: only one program can own the Touch.
Click the window once so it gets the keys. Every change pops up on screen and prints in the terminal.

| key | does | when |
|---|---|---|
| button 1 | hold = engage (clutch / deadman) | |
| button 2 | only with `gripper:=button` (touch_teleop): gripper open / closed, published on `/hapkit/gripper_cmd`. By default the Hapkit handle drives it (so101_teleop `hapkit_bridge`) | the arm follows while button 1 is held |
| `F1`–`F4` | study condition **C1–C4** in one press (mode, filter, band off, K/α from the config); shown in the top line, sent in `/touch/metrics`. `condition:=N` at launch | button released |
| `c` | mode: **OFF → IMPEDANCE → CBF** (wall turns grey / red / blue) | button released |
| `f` | CBF filter on the arm in **every** mode (the paper's user-study setup) | button released |
| `h` | rubber band (tracking force) on/off | button released |
| `o` | camera obstacles on/off (CBF barriers from `/perception/obstacles`) | button released |
| `v` | contact click on/off (vibration on impact, below) | button released |
| `p` | park: the real arm walks to its folded rest pose at 0.5 rad/s (button 1 cancels). Do it before Ctrl+C | button released |
| `↑` / `↓` | K × / ÷ 1.25 (how fast the arm chases your hand), 1–30 /s | anytime |
| `→` / `←` | α × / ÷ 1.25 (how fast it may approach the wall), 0.5–100 /s | anytime |
| `1`–`5` | K/α = 0.5 / 1 / 2 / 3 / 5 (sets α = K / ratio) | anytime |
| `q` | quit | |

## How it works

**1. Map (clutch).** Pressing button 1 stores the stylus pose and the real arm pose, so engaging never jumps.
Then `x_hand = anchor + 2 · signs · (stylus − stylus anchor)`. Push in → forward, right → right, up → up.
The hand drives the wrist point; tilt bends the wrist. The yellow dot is drawn at the gripper tip it commands.

**2. The arm follows your hand** (paper Fig. 4, eq. 7), every 1 ms in `haptics.cpp` `update_target`:

```
u = K·(x_hand − x_cmd)      the commanded point chases the hand (K = 10 /s: 0.1 s lag)
[CBF filter on u]           CBF mode, or every mode with [f]
x_cmd += u·dt               then: floor backstop -> analytic IK -> joint speed limit -> arm
```

**3. The three modes** (all act on the gripper tip)

| | OFF | IMPEDANCE (eq. 9–10) | CBF (eq. 14–35) |
|---|---|---|---|
| arm | goes where you go: **hits the table** | **not stopped**: overshoots like OFF | filter slows it **before** the wall, never crosses |
| you feel | nothing | spring `k·d − b·v` once **your hand** is past the wall | **damping** ∝ how hard the filter brakes, then the wall |
| code | | `wall_force_mag` on `hand_depth` | `cbf_filter`, `cbf_removed` |

**CBF filter, step by step** (`haptic_math.hpp` `cbf_filter`):

| step | equation | meaning |
|---|---|---|
| barrier (eq. 16) | `h = n·(x_tip − wall)` | tip height above the wall; safe while `h ≥ 0` |
| CBF rule (eq. 14) | `n·u* ≥ −α·h` | approach at most α × height |
| filter (eq. 26, 29) | `Ψ = n·u + α·h`; if `Ψ < 0`: `u* = u − Ψ·n` | the closest safe command: only the part of `u` into the wall is cut |
| force (eq. 23, 32) | `F = D·(u* − u) = −D·Ψ·n` | the harder the filter brakes, the harder you're pushed back (D = 40 N·s/m) |

**When the CBF force starts** depends on **K/α** (eq. 35). Our test (`test_cbf`) reproduces it:

| K/α | force starts | test (hand at 5 cm/s) |
|---|---|---|
| 3 (key `4`, default) | **before** your hand reaches the wall, if you come in too fast | 9.9 mm before |
| 1 (key `2`) | **at** the wall, like the impedance wall | at the wall |
| 0.5 (key `1`) | only once your hand is **past** the wall (the paper: avoid) | 2.5 mm past |

**Camera obstacles** (`so101_perception`): each obstacle is a vertical cylinder. Beside it the barrier is the
distance to the side; above it, the height over the top, so you can reach over it. Each obstacle gets one rule per
link, all 3 cm thick plus `obstacles.margin` (1 cm): the **gripper** (wrist → tip), the **forearm**
(elbow → wrist) and the **upper arm** (shoulder → elbow). The closest of 9 points on each link decides.

**Whole arm** (`arm_barriers.hpp`, `obstacles.whole_arm: true`). The filter's variable is still the wrist's
velocity `u` (3 numbers). The gripper moves with `u`. The elbow and shoulder don't: when the wrist moves, the IK
bends pan, lift and elbow, so a link point moves by `v = J_p J_W⁻¹ u` (J = how the point moves per joint). Its rule
`∇h·v ≥ −α·h` becomes `(J_W⁻ᵀ J_pᵀ ∇h)·u ≥ −α·h`, still linear in `u`, so it drops into the same QP. The wall also
acts on the whole gripper body (pointing down: the tip; tilted: the jaws' underside) and on the elbow.
`whole_arm: false` is the paper's setup: tip vs wall, gripper vs obstacles.

**Tilt goes through the barriers too.** `u` only moves the wrist point; tilting the stylus swings the gripper
about it (16 cm, ~2.8 cm at the tip per 10° of stylus). With the filter on, the tilt follows the stylus freely
and only stops where the gripper would enter a margin (wall or obstacle; no deeper if already inside). No CBF
slow-down for tilt: the Touch can't push back on it, so easing off felt like a sticky wrist; the margin is the
buffer. Roll is free: the gripper is a cylinder about its own axis.

If a link is already inside an obstacle's margin (a box set down against the arm, camera noise), its rule becomes
"don't go deeper": the arm never moves on its own, and the rules can't contradict each other.

With several rules at once the filter is a small QP: `u* = argmin |u* − u|²` subject to every `∇hᵢ·u* ≥ −α·hᵢ`
(`cbf_qp`; with one rule it is exactly the closed form above, and the test checks that). Rules that can't be
active (`α·h ≥ |row|·|u|`) are skipped first. The force is `D·(u* − u)` in whatever direction the filter pushed,
so you feel the obstacle like the wall. Obstacles act wherever the filter runs: CBF mode, or any mode with `f`.
Worst case (8 obstacles × 3 links + 2 wall rules, all close) 150 µs per tick; usually far less.

**4. Forces** (felt at the stylus)
- **Impedance wall** (IMPEDANCE): 400 N/m spring + damping on how far your hand is past the wall.
- **CBF force** (CBF): `D × speed removed`, + the same damping. Past the wall it feels like a D × K spring (≤ 400 N/m).
- **Rubber band** (eq. 8, every mode, `h`): `Kp·(x_robot − x_hand)`, Kp = 15 N/m. Robot = the real arm if heard,
  else the commanded arm. You feel where the arm is and how far it lags.
- **Contact click** (IMPEDANCE and CBF, `v`): when your hand hits the wall, or the arm gets stopped by an obstacle,
  a short decaying vibration `amp · e^(−t/15 ms) · sin(2π·120 Hz·t)`, amp = 8 N/(m/s) × impact speed (≤ 1.2 N).
  Real hard surfaces ring like this on impact; adding it makes the 400 N/m wall feel much harder than more
  stiffness could (event-based haptics, Kuchenbecker, Fiene & Niemeyer 2006). It goes on after the slew limit
  (which would smooth it away), starts at zero, dies in ~75 ms, and can't repeat within 0.15 s. `transient:` in the yaml.
- **Reach:** a spring toward what the arm can actually reach. **Damping:** light, on a 30 Hz low-passed velocity.

**5. Floor backstop** (not in the paper): in every mode the commanded tip never goes below the table
(`wall.floor_below` = 1.2 cm under the wall: 3 mm above the table, so the gripper never presses into it). OFF and IMPEDANCE go down to just above the table.

**Differences from the paper (say this in the talk):**
- Barriers: one plane + vertical cylinders from the camera (no spheres).
- The QP is over the commanded point's velocity (task space). The paper's is over joint velocities with
  actuator limits (eq. 22); our joint limits come after it (IK clamps + speed limit).
- The barrier is on the commanded arm (kinematic model, as the paper assumes); the real arm sags ~0.5–1 cm.
- K = 10 /s instead of 1.25 /s (a fixed SO-101, not a slow mobile base). Paper's Kd ≈ 0.01 is left out of the rubber band.

**6. Threads.** Haptics at 1 kHz (never waits: `try_lock` only), the window on the main thread, ROS on a spin thread.

## Files

| file | what |
|---|---|
| `include/touch_driver/haptic_math.hpp` | map, wall, **CBF filter**, safety filter, hard caps |
| `include/touch_driver/kinematics.hpp` + `src/kinematics.cpp` | analytic FK/IK; geometry and meshes from the URDF |
| `include/touch_driver/shared.hpp` | settings, modes, data shared between threads |
| `src/haptics.cpp` | CHAI3D device, 1 kHz loop (modes, forces), window, keys |
| `src/touch_node.cpp` | ROS params, topics, metrics |
| `config/touch.yaml` | every setting |
| `test/` | math + CBF tests (incl. eq. 35); FK/meshes vs KDL; IK round trip and sweep |

## Safety (the Touch is expensive)

| layer | against |
|---|---|
| `enable_force:=false` by default | forces while testing |
| deadman: button 1 held, fresh press only | force or motion with no hand on the stylus |
| 0.5 s engage ramp | a kick on engage |
| `safe_force`: NaN → fault, \|F\| clamp, slew limit | bugs, steps, buzz (also smooths live K/α changes) |
| contact click: hard cap 1.5 N, starts at 0, dies in ~75 ms, 0.15 s lockout, total \|F\| still ≤ 2.5 N | a click turning into a sustained buzz |
| hard caps compiled in: 2.5 N, 400 N/m, 4 N·s/m, 200 N/s; CBF D × K ≤ 400 N/m | a bad YAML value or key press |
| floor backstop | driving the gripper into the table |
| follower watchdog 0.1 s; fault latch until `/touch/clear_fault` | stale data, bad readings |
| shutdown: 10 ticks of zero force, then close | Ctrl+C mid-contact |

2.5 N is about 3× the Touch's continuous rating (0.88 N): taps and short presses are fine, don't lean on the wall for long.
The Touch can't render stiffer than 400 N/m, so "harder" comes from the 2.5 N cap (the spring saturates at 6 mm, not
4 mm), the 200 N/s slew (full force in ~12 ms) and the wall damping 2.5 (no bounce).

## Topics

| name | type | meaning |
|---|---|---|
| `/leader/joint_states` | JointState | 5-joint arm target, 100 Hz |
| `/leader/engaged` | Bool | deadman: teleop moves the follower only while true |
| `/follower/joint_states` | JointState | input: real arm |
| `/perception/obstacles` | Float64MultiArray | input: [id, x, y, r, z_top] per obstacle (m, arm frame) |
| `/follower/temperatures` | Float64MultiArray | input: 6 servo temperatures [C], shown in a column on the right of the window, with a summary line (green OK, orange ≥ 45, red ≥ 48, STOP at 55) |
| `/touch/force` | Float64MultiArray | [fx, fy, fz] N sent to the Touch |
| `/touch/metrics` | Float64MultiArray | [t, mode, engaged, cmd tip h, real tip h, \|F\|, K, α, filter on, condition 0–4, obstacle clearance] per follower state; h = height above the wall (m), clearance = commanded arm to the nearest obstacle incl. margin (m, −1 = none) |
| `/touch/clear_fault` | std_srvs/Trigger | clear a latched fault (button released) |

No geometry_msgs: Smart App Control blocked that DLL.

## Tuning (`config/touch.yaml`, rebuild after editing)

- Wrong direction → `map.axis_signs`. Tilt inverted → `map.pitch_gain`. Twist inverted → `map.roll_gain`.
- Impedance wall bounces → raise `wall.damping` (≤ 4). Buzzes → lower `wall.damping`, then `velocity_lpf_hz`.
- CBF start values: `wall.cbf_gain` (K), `wall.cbf_alpha` (α), `wall.cbf_damping` (D). Keys change K and α live.
- Rubber band too strong/weak → `tracking.stiffness`.
