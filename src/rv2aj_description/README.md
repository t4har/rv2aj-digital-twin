# rv2aj_description

URDF, meshes and RViz display for the Mitsubishi MELFA RV-2AJ (5 axes: J1, J2, J3, J5, J6; no J4).
This is the model layer of the digital twin. It contains the arm only, without the workcell.

## Use

```bash
cd ~/projects_ws/digital_twin_rv-2aj
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rv2aj_description
source install/setup.bash
ros2 launch rv2aj_description display.launch.py
```

The slider window needs `ros-jazzy-joint-state-publisher-gui`. Without it the robot just shows in its zero pose.
Pass `gui:=false` when joint states come from somewhere else, such as the real robot.

Run the tests from this folder with `python3 -m pytest test/`.

## Frames

| Frame | Where |
|---|---|
| `world` | Same as `base_link`. It fixes the robot for Gazebo. |
| `base_link` | Centre of the base mounting face, z up, x towards the robot's front. Same origin as the CR1 controller's base frame. |
| `waist_link` … `flange_link` | One per moving link, at its joint (J1, J2, J3, J5, J6) |
| `tool0` | Centre of the flange face, 72 mm past J5, z pointing out of the flange |
| `gripper_base`, `gripper_finger_left/right` | The generic gripper (see below) |
| `tcp` | Grasp point between the fingers, 10 mm above the fingertips (90 mm past `tool0` with the default size) |

When all joints are at 0 the arm points straight up, as on the real robot. J2, J3 and J5 all turn about +y, so positive angles tip the arm towards +x.

## Where the numbers come from

| Item | Source | Checked how |
|---|---|---|
| Link spacing 300 / 250 / 160 mm | Joint axes measured in the GrabCAD model (Abedloo 2014, `grabcad/`) | Matches the published kinematics exactly |
| Flange distance 72 mm | Kinematics used by Talvoja (2021) and TheMalaland | A real controller reply (JPOSF 0/21.19/72.78/–/86.03/0 gives PPOSF X250 Y0 Z450 B180) is reproduced to under 0.5 mm (`test_kinematics.py`) |
| Joint limits and max speeds | Mitsubishi spec | `test_joint_limits_match_spec` |
| Meshes | GrabCAD IGES, exported per link with OpenCascade | Rendered at several poses; links meet at the joints |
| Collision meshes | Convex hull of each link | n/a |
| Masses and inertias | The spec's 17 kg spread by CAD volume (uniform density 1264 kg/m³) | **Estimate only** |
| Joint efforts | Placeholders for simulation | **Not from a datasheet** |

## Gripper

The real gripper isn't known yet, so this is a **generic 2-finger parallel gripper** built from boxes. Every dimension is in [config/gripper.yaml](config/gripper.yaml): adapter, body, fingers, stroke, closed gap and `tcp` position. Measure your gripper and edit that file. Nothing else needs to change.

- `gripper_finger_joint`: 0 = closed, `stroke` (12 mm) = fully open, per finger.
- `gripper_finger_right_joint` mirrors it with a URDF mimic (multiplier −1).
- `xacro rv2aj.urdf.xacro gripper:=false` gives the bare arm.

## Still to check on the real robot

1. **J1 and J6 sign.** The real data only covered J1 = J6 = 0. Jog J1 by +10° on the pendant and confirm the twin turns the same way (counter-clockwise seen from above). Do the same for J6.
2. **Front of the base.** The mesh assumes the longer part of the base (the cable connectors) is at the back (−x). Compare with your robot.
3. **Flange part length.** The CAD flange part reaches 104.5 mm past J5, but the controller's flange point is at 72 mm. `tool0` uses 72 mm. Measure your flange to see whether the CAD part includes an adapter.
4. **Gripper.** Measure the real one and update `config/gripper.yaml`.

## Licensing

The code and URDF are MIT-licensed (see the repository's `LICENSE`). The meshes are derived from a GrabCAD community model by E. Abedloo and are **not** covered by the MIT licence. See [meshes/README.md](meshes/README.md) for credit and terms.
