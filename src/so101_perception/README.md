# so101_perception: obstacles from an overhead depth camera

An Intel RealSense D455 looks down at the table. Anything standing on the table becomes an obstacle (a vertical
cylinder), published for the CBF. No tags on the objects. The arm is cut out of the image using its joint angles.

## Setup (once)

1. Mount the D455 0.6–1 m from the table, looking down at the arm's workspace. Plug it into **USB 3** (blue port).
   It can't see closer than ~0.5 m.
2. `python -m pip install -r requirements.txt` (adds `pyrealsense2`), then build.
3. Calibrate where the camera is, with one tag (printed, or on a phone screen), only for this step:
   ```powershell
   ros2 run so101_perception make_tag                              # writes aruco_tag0.png
   ros2 run so101_perception calibrate --tag-x 0.289 --tag-y 0.0 --tag-z 0.009
   ```
   Lay the tag flat, **top edge facing away from the robot**, centered in front of the arm. `--tag-x` is from
   `base_link`, which is 3.9 cm behind the shoulder motor's center (25 cm from the motor → 0.289).
   `--tag-z` = how high the tag sits above the table (a phone's thickness; 0 for paper).
   **Height and tilt come from the table plane in the depth image** (thousands of points, accurate); the tag only
   gives position and heading, so its size doesn't matter. Saves `~/.so101/camera_pose.yaml`.
   Re-run it whenever the camera moves.

## Run

```powershell
ros2 launch so101_teleop touch_teleop.launch.py ...    # terminal 1 (gives /follower/joint_states for the arm mask)
ros2 run so101_perception obstacles                    # terminal 2
ros2 topic echo /perception/obstacles                  # [id, x, y, r, z_top] per obstacle, metres, arm frame
```

Window: camera view + top view. Green = obstacle, orange = frozen (the arm is close), blue = arm mask.

**Measured by touch (the demo default)**: `ros2 run so101_perception touch_measure` with the arm limp and the
driver read-only; touch each object's side 3+ times with the jaw tip. A circle fit with the object's known radius
gives its centre (~2-3 mm, outliers dropped) in the arm's own frame, saved to `~/so101_demo/obstacles.yaml`.
The layout measured on 2026-12-07 ships as `config/demo_obstacles.yaml`; `obstacles:=static` uses it when the
home file doesn't exist. Steps: [README, Re-measure the objects](../../README.md#re-measure-the-objects).

**Snapshot for demos** (`snapshot.py`): press `s` in the window. Each obstacle is matched to a hand-measured
object in `config/demo_objects.yaml` (by height and width) and saved to `~/so101_demo/obstacles.yaml`: the
camera's position, the measured size. Stacked objects (a candle on a wide base) get one cylinder per layer.
Unknown blobs are written commented out. Then `static_obstacles` (or `obstacles:=static` on the teleop launches)
publishes that file, no camera. Edit the file by hand if something is off.

## How it works (`geometry.py`, tested in `test/test_geometry.py`)

| step | what | why |
|---|---|---|
| depth → points | pinhole model: `x = (u − cx)·z / fx`, `y = (v − cy)·z / fy` | every pixel becomes a 3D point |
| camera → arm frame | `p_arm = R·p_cam + t` from the calibration | obstacles must be where the CBF works |
| crop | keep 1.5–30 cm above the table, inside the workspace | removes the table and the room |
| arm mask | URDF forward kinematics → capsules (5 cm) around each link; drop points inside | the arm isn't an obstacle |
| edges | drop pixels where depth jumps > 1.5 cm to a neighbour | "flying pixels" at edges smear the outline |
| blobs | top-down 1 cm grid; touching full cells = one blob | groups points into objects |
| shape | center = smallest circle around the **top** points; radius = farthest point + 3 mm | a tilted camera sees the whole top but only the near side: the plain average was 2 cm off |
| tracking | must appear in 3 frames; smoothed; dropped after 1 s unseen | no flicker |

**Nothing is detected without fresh joint angles** (the arm couldn't be cut out, so it would become an
obstacle). Start teleop first. An obstacle the arm passes through is the arm itself and is dropped.

**When the arm is close to an obstacle, the obstacle is frozen** where it was last seen. From above, the arm
hides it, and the arm mask eats its edge, so what the camera sees there is wrong. This assumes obstacles don't
move while the arm is near them. New blobs right next to the arm are ignored (leftovers of the arm itself).

## Limits

- Things lower than 1.5 cm are table. Calibration errors of a few mm tilt the table: if the far edge shows up as a
  blob, re-calibrate or raise `z_range`.
- Overhangs are filled down to the table (a cylinder from the table to the top).
- The far side is never seen. For straight-sided things the top rim fixes that; for something that bulges on
  the far side, the CBF's safety margin has to cover it.
- Shiny or black objects give poor depth.

## Tests

```powershell
$env:PYTHONPATH = "$PWD\src\so101_perception;$env:PYTHONPATH"; python -m pytest src/so101_perception/test -q
```
