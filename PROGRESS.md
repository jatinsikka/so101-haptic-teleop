# Progress: SO-101 haptic teleop

## Status (2026-11-15)

| part | status |
|---|---|
| Touch → real SO-101 teleop | **Working.** Push in = forward, tilt bends the wrist, wall 1.5 cm above the table |
| Fixture | OFF / IMPEDANCE / CBF (`c`), filter always (`f`), rubber band (`h`), K and α live (arrows, `1`–`5`). 400 N/m, 2.5 N, 200 N/s |
| Metrics | `wall_metrics` logs every approach; first run analysed (below) |
| Follower | All 6 servos answer, 28–30 °C at rest. Servo 1 (pan) overheated once (72 °C) in an early run |
| Perception | `so101_perception`: D455 → `/perception/obstacles`. Built + unit-tested; not yet calibrated on the real setup |
| Hapkit | Not started (teammate's Hapkit code is separate) |

**Next:** test Phase 1 on the arm, then ~10 approaches per setting (OFF, IMPEDANCE, CBF at K/α 1/3/5) for the slide.

## First wall measurements (run 2026-11-15 22:35, fast profile, old PROXY wall vs first CBF)

| | PROXY (29) | CBF α 10 (8) |
|---|---|---|
| dynamic overshoot | 0.2 mm | 0.2 mm |
| sag (real arm below its command) | 3.3 mm | 6.7 mm |
| approach speed at the wall | **405 mm/s** | **221 mm/s** |

- This arm barely overshoots: the target stops at the wall and the servos are position-controlled.
- "Table hits" were gravity **sag** (~1 cm below the command in free space), not overshoot.
- **The CBF's measurable effect is approach (impact) speed: about half.**
- Caveats: only 8 CBF approaches; one CBF approach commanded the tip 7 mm below the wall for an instant (not yet explained).

## Decisions

| when | decision | why |
|---|---|---|
| 11-04 | ROS 2 native on Windows, not WSL | USB serial, webcam and haptic timing are bad in WSL |
| 11-05 | Touch is the leader (no SO-101 leader arm) | not enough USB ports |
| 11-06 | CHAI3D + Cartesian IK | Jatin knows CHAI3D; the Hapkit does the gripper |
| 11-06 | CHAI3D window instead of RViz | Smart App Control blocked RViz |
| 11-06 | one IK branch, elbow ≥ 20° from straight, joint speed limit | the first test was erratic |
| 11-15 | hand drives the wrist point; dot drawn at the tip | tip control made tilt swing the whole arm (jittery) |
| 11-15 | paper: Bloom et al., *Haptic virtual fixtures using CBFs* (ToH 2026) | covers the walls and the planned camera barriers |
| 11-15 | measure approach speed + sag, not just "below the wall" | sag dominated the raw numbers |
| 11-16 | CBF rebuilt to the paper: tracking `u = K·gap`, filter `Ψ`, force `D·(u* − u)`, knob = K/α | match Bloom et al.; demo their eq. 35 live |
| 11-16 | stiffer contact: 1.5 N, 50 N/s, wall damping 1.5 | 400 N/m is already the Touch's max |
| 11-16 | removed the contact tap and the tip-control option | unused; tip control made the arm jittery |
| 11-16 | Phase 1 of the paper demo: modes OFF / IMPEDANCE / CBF, `f` filter always, rubber band (eq. 8), live K and α, floor backstop | the paper's three conditions + its K/α result, live |
| 12-01 | 1 ms Windows timers, driver + teleop at 100 Hz, teleop cap above the Touch limit, servo P 24 / D 32 / accel 100 | arm was jerky + slow: 50 Hz loops fired every 15/31 ms (std 7 ms -> 0.6 ms); teleop capped at 1 rad/s under the Touch's 2 |
| 11-16 | IMPEDANCE leaves the arm free; old proxy and follower-feedback spring removed | shows the paper's point (impedance needs a violation); the rubber band replaces the feedback spring |
| 11-16 | harder wall: 2.5 N, 200 N/s slew, wall damping 2.5 (caps 2.5 N, 4 N·s/m, 200 N/s) | 400 N/m is the Touch max; at 1.5 N / 50 N/s the spring saturated at 4 mm and took 30 ms to rise |
| 12-01 | perception: overhead RealSense D455, depth blobs (no tags on objects), arm masked by URDF FK, obstacles frozen near the arm | D455 was on hand; depth needs no markers; overhead sees obstacles before the arm gets close |
| 12-01 | camera obstacles as CBF barriers: cylinder distance, wall + obstacles in one small QP (task space), force D·(u* − u) | the closed form only handles one rule; brute-force active sets are exact and take 40 µs for 17 rules |
| 12-01 | leader arm path: joint-space CBF QP (eq. 22) in teleop, 5 joint speeds, wall + obstacles on gripper and forearm + joint limits + speed limits; own active-set solver | the leader gives joint angles; every point has its own Jacobian so the forearm is covered; installing a QP package was blocked, and an exact projection solver is ~40 lines (tested vs brute force) |
| 12-06 | whole-arm CBF on the Touch path: forearm + upper arm vs obstacles, gripper body + elbow vs the wall, rows `J_W⁻ᵀ J_pᵀ ∇h` in the same 3-variable QP; obstacle rules "don't go deeper" when inside; skip rules that can't be active | the paper draft admits the forearm and cup aren't protected; keeping u = wrist velocity keeps the exact solver (150 µs worst case, 26 rules); pushing out of a margin moved the arm on its own and froze it when two links were inside |
| 12-06 | arm target brakes: per joint, speed <= max_joint_speed and braking <= max_joint_accel (80 % of the servo accel, set by the launch profile), stopping on the target (v <= sqrt(2 a d)) | fast stops wobbled: the target stopped in 1 ms and kicked the servos into ringing. Sim (5 Hz, damping 0.3): overshoot 2.1 -> 0.7 deg. The rest is servo damping (D gain) |
| 12-06 | live tuning: `ros2 run so101_teleop tune` (sliders), arm speed + braking (touch_node), servo P/D/accel (driver writes them from its loop), teleop cap; `arm_speed:=` / `brake:=` launch args | the braking limiter alone wasn't enough and felt slower: find the sweet spot by feel on the real arm |
| 12-06 | `ros2 run so101_teleop servo_sweep`: automatic P x D, accel, speed sweep (launch stopped), scores time-to-still, lag, overshoot, jitter, sag; prints the launch line. `arm_speed:=` now also raises the servo's GOAL_SPEED and teleop's cap | tuning by feel was slow; normal profile's GOAL_SPEED 2000 (3.07 rad/s) silently capped faster arm speeds |
| 12-06 | sweep result -> new normal profile P 24 / D 16 / accel 160, 3 rad/s (fast: D 16). `servo_sweep --per-joint` tunes each joint alone and compares per-joint vs one setting on the combined move | real arm: D >= ~32 (P 24-28) or P 32 buzzes 1-1.5 deg and never settles; old normal P24/D32 was on that edge (clean once, buzzed on the repeat). Lag ~80-100 ms in every setting |
| 12-06 | per-joint servo gains in the normal profile: lift P24/D8/acc254, elbow P32/D24/acc160, wrist P32/D24/acc254 (driver params `p_gains`, `d_gains`, `accels`; a `p_gain:=` etc. override drops them) | `servo_sweep --per-joint`: pan/wrist gain nothing on the combined move; lift+elbow per-joint 600 vs 640 cost at every speed. Lift sags 3.6 deg at P24 (gravity): the biggest accuracy error left |
| 12-06 | `profile:=stable` (new default): P 24 / D 24, accel 100, 2.5 rad/s, brake 12.3, elbow + wrist P 28 / D 16; `profile:=normal` keeps the swept per-joint set, `fast` unchanged | the swept set felt fast but shook with the arm half extended or more (sweep was done in a raised, compact pose); the old profile felt calmer |
| 12-06 | study tools: F1-F4 = C1-C4 presets in the Touch window (`condition:=N` at launch; condition + obstacle clearance added to `/touch/metrics`); `trial_logger` (space = trial, per-participant trials + samples CSVs outside the repo, condition order + NASA-TLX reminders, resume) | the demo and the study both needed one-press conditions and per-trial measures; 3 keys per condition was error-prone in front of participants |
| 12-06 | contact click: decaying 120 Hz sinusoid on impact (hand into the wall, or arm stopped by an obstacle in CBF), amp = 8 N/(m/s) x speed <= 1.2 N, after the slew limit, 0.15 s lockout; `[v]` toggles; IMPEDANCE/CBF only | the wall is already at the Touch's limits (400 N/m, 2.5 N, 200 N/s); event-based transients make it feel harder without more stiffness |
| 12-06 | CHAI3D viewer mode (`viewer:=true`, no Touch): ghost = SO-101 leader arm, solid = real arm, wall + obstacles + temps; opens with `leader_teleop` (`gui:=false` = off). Leader launch keeps accel 254 on every joint | demo contrast: CBF without haptics stops the arm but the leader in your hand drifts away; the window shows it |

## Gotchas
- **Every terminal:** `. .\ros2_env.ps1` (loads MSVC + ROS). Without it: `ModuleNotFoundError: so101_teleop`.
- **No symlink-install:** Python runs the copy in `install\`, so rebuild after edits.
  A running launch locks `teleop.exe`: stop it before building `so101_teleop`.
- **C++:** always build with `-DCMAKE_BUILD_TYPE=Release` (it must match the ROS binaries).
- **Smart App Control** blocked unsigned files, more over time: RViz, geometry_msgs, then cmake, yaml, rclpy and our
  own exes (`WinError 4551`, exit code 3236495362). It is now **off** on the tower.
  `ros2_env.ps1` still points colcon at Visual Studio's CMake.
- **Exit code 3221225786 on Ctrl+C** is normal (`STATUS_CONTROL_C_EXIT`).
- **One owner per device:** close Touch Smart Setup / CHAI3D demos; stop the launch before scripts use COM3.
- **No servo replies on an open port** = 12 V off, bus cable loose, or a servo in thermal cutoff.
- **Servo gains live in RAM:** they persist after Ctrl+C until the next launch or power-off.
- **CHAI3D:** `getPosition()` returns false on success. Rotation column 0 is the stylus axis (tip → back).
- **`.solution/` is gitignored.** Never push it.

## Open items
- [ ] Full metrics run (OFF vs IMPEDANCE vs CBF at several K/α), then the slide.
- [ ] Explain the one CBF sample commanded below the wall.
- [ ] Reduce sag (torque limit / gains) or raise the wall so table hits mean overshoot.
- [ ] Hapkit gripper (`/hapkit/gripper_cmd`), then the camera barriers (CBF around detected objects).
