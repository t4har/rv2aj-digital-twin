# rv2aj_bringup

Runs the RV-2AJ under `ros2_control` with a `joint_trajectory_controller` (`arm_controller`) and a `joint_state_broadcaster`.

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
| `real` | *to be added with the serial driver* | The physical robot |

The launch files clear the snap VS Code terminal variables that make RViz and Gazebo crash, so they also work from VS Code's terminal.

Checked on 2026-11-29: in both modes the controllers come up active and the demo trajectory succeeds. Commanding the real-robot sample pose (0/21.19/72.78/86.03/0°) in Gazebo puts `tool0` at (0.250, 0.000, 0.450) m, matching the controller.
