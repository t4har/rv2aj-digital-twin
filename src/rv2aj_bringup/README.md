# rv2aj_bringup

Runs the RV-2AJ under `ros2_control` with:
- a `joint_trajectory_controller` (`arm_controller`);
- a gripper controller (`gripper_controller`, action `/gripper_controller/gripper_cmd`);
- a `joint_state_broadcaster`.

```bash
cd ~/projects_ws/digital_twin_rv-2aj && source install/setup.bash
ros2 launch rv2aj_bringup sim.launch.py                  # Gazebo + RViz
ros2 launch rv2aj_bringup sim.launch.py headless:=true   # Gazebo without its window
ros2 launch rv2aj_bringup sim.launch.py hardware:=mock   # no physics: follows commands exactly
ros2 run rv2aj_bringup demo_trajectory.py                # in a second terminal: move through 4 poses
```

| Mode | Hardware plugin | Use for |
|---|---|---|
| `gz` | `gz_ros2_control/GazeboSimSystem` | Physics: gravity, inertia, collisions |
| `mock` | `mock_components/GenericSystem` | Fast tests, MoveIt development |
| `real` | none: `rv2aj_driver` talks to the CR1 (use `rv2aj_moveit_config moveit.launch.py hardware:=real`) | The physical robot |

Open or close the gripper (position = opening per finger, 0 to 0.012 m):
```bash
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.012}}"
```

**Gazebo and the second finger:** Gazebo's default physics engine (DART) can't simulate mimic joints. So in Gazebo only:
- the second finger is a separate joint with its own controller (`gripper_mimic_controller`);
- `gripper_mimic_relay.py` sends it the mirrored position.

I first tried Bullet-Featherstone physics, which supports mimic joints, but `ros2_control` didn't start under it. A forward command controller on that joint didn't move it either.

The launch files clear the snap VS Code terminal variables that make RViz and Gazebo crash, so they also work from VS Code's terminal.

Checked on 2026-11-29: in both modes the controllers come up active and the demo trajectory succeeds. Commanding the real-robot sample pose (0/21.19/72.78/86.03/0°) in Gazebo puts `tool0` at (0.250, 0.000, 0.450) m, matching the controller.
