# rv2aj_moveit_config

MoveIt 2 for the RV-2AJ. It is written by hand rather than with the Setup Assistant.

```bash
cd ~/projects_ws/digital_twin_rv-2aj && source install/setup.bash
ros2 launch rv2aj_moveit_config moveit.launch.py                # fake hardware + RViz MoveIt panel
ros2 launch rv2aj_moveit_config moveit.launch.py hardware:=gz   # same, on Gazebo physics
ros2 launch rv2aj_moveit_config moveit.launch.py hardware:=real port:=/dev/ttyUSB0          # real robot (see rv2aj_driver)
ros2 launch rv2aj_moveit_config moveit.launch.py hardware:=real port:=/tmp/rv2aj_fake_cr1  # fake CR1

# second terminal:
ros2 run rv2aj_moveit_config move_to_point.py 0.25 0.0 0.45 --down   # tool to a point, pointing down
ros2 run rv2aj_moveit_config move_to_point.py 0.20 0.15 0.30         # position only
ros2 run rv2aj_moveit_config move_to_point.py --named home           # named pose: home, ready
```

## The 5-axis limitation

The arm has 5 axes, so it can't reach an arbitrary position *and* orientation. Instead:
- **IK** is KDL with `position_only_ik`, which solves for the tool position only.
- **`--down`** adds the orientation a 5-axis arm can still hold: tool axis vertical, any rotation about it.
- **In RViz,** tick *Approx IK Solutions* in the MotionPlanning panel before dragging the goal marker. Otherwise most dragged poses have no exact solution.
- **For mixed position + partial orientation goals,** `pick_ik` handles them better: `sudo apt install ros-jazzy-pick-ik`.

## Files

| File | Contents |
|---|---|
| `config/rv2aj.srdf` | Group `arm` (base_link to tool0), poses `home` (straight up) and `ready` (real sample pose), collision exceptions |
| `config/kinematics.yaml` | KDL, position-only |
| `config/joint_limits.yaml` | Speeds from the spec. **Accelerations are guesses.** Default speed scaling is 30 %. |
| `config/moveit_controllers.yaml` | Uses `arm_controller` from rv2aj_bringup |

Only adjacent links have collision checking turned off. A sample of 1500 random poses found 1.5 % in genuine self-collision (wrist or flange folding into the base, waist or upper arm), and MoveIt correctly refuses those.

## Checked on 2026-11-29

Fake hardware and Gazebo both work:
- (0.25, 0, 0.45) with `--down` reached within 0.8 mm, tool vertical. The joints match the real controller sample to within 1.5° (J6 differs, which is fine because it is free with `--down`).
- (0.20, 0.15, 0.30) reached within 0.9 mm. (0, −0.30, 0.20) with `--down` reached within 0.5 mm.
- (0.60, 0, 0.30), which is out of reach, is refused.
- `home` and `ready` reached.
