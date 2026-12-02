# Mitsubishi MELFA RV-2AJ digital twin (ROS 2 Jazzy)

A digital twin of the **Mitsubishi MELFA RV-2AJ**, a 5-axis educational arm with a CR1 controller. It includes:
- a validated URDF model;
- Gazebo and fake-hardware simulation;
- MoveIt 2 motion planning;
- a serial driver for the real CR1 controller;
- a MELFA BASIC program checker;
- workspace and cycle-time analysis;
- a browser interface to watch and command the robot, build step programs (waypoints, gripper, waits) and run them on the real arm.

> **Status:** the driver has run on a real RV-2AJ (CR1, software Ver.K9) over a USB–RS-232 adapter at 9600 baud, 8E2. It reads joints and positions, and moves the arm from the browser with hold-to-move. Step programs, the example programs and the gripper commands are so far tested only in simulation and against the built-in fake CR1 controller. Read the safety notes before connecting a robot.

## Packages

| Package | What it does |
|---|---|
| [rv2aj_description](src/rv2aj_description) | URDF/xacro, meshes, generic parallel gripper, RViz display |
| [rv2aj_bringup](src/rv2aj_bringup) | `ros2_control` with Gazebo (`gz`) or fake hardware (`mock`) |
| [rv2aj_moveit_config](src/rv2aj_moveit_config) | MoveIt 2 (position-only IK for the 5-axis arm), move-to-point and pick-and-place demos |
| [rv2aj_driver](src/rv2aj_driver) | CR1 serial driver (RS-232): read-only mirror mode and command mode, plus a fake CR1 for testing |
| [rv2aj_melfa](src/rv2aj_melfa) | Check, preview and play MELFA BASIC programs and `.POS` files; reachability maps and cycle-time estimates |
| [rv2aj_web](src/rv2aj_web) | Browser interface (three.js): live 3D view, jog, move to point, gripper, step programs that run on the real arm, MELFA programs, workspace map; light/dark, English/French/Arabic |

## Quick start

Needs Ubuntu 24.04 with ROS 2 Jazzy:

```bash
sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control \
  ros-jazzy-ros-gz ros-jazzy-moveit ros-jazzy-joint-state-publisher-gui python3-serial

mkdir -p ~/rv2aj_ws && cd ~/rv2aj_ws
git clone https://github.com/t4har/rv2aj-digital-twin.git .
colcon build && source install/setup.bash
```

| To… | Run |
|---|---|
| See the model with joint sliders | `ros2 launch rv2aj_description display.launch.py` |
| Simulate with physics | `ros2 launch rv2aj_bringup sim.launch.py` |
| Plan with MoveIt | `ros2 launch rv2aj_moveit_config moveit.launch.py` (add `hardware:=gz` for Gazebo) |
| Move to a point | `ros2 run rv2aj_moveit_config move_to_point.py 0.25 0 0.45 --down` |
| Pick and place | `ros2 run rv2aj_moveit_config pick_place_demo.py` |
| Check a MELFA program | `ros2 run rv2aj_melfa melfa_run program.mb4 --check --floor 0` |
| Workspace and cycle-time report | `ros2 run rv2aj_melfa workspace_map` |
| Use it from a browser (simulation) | `ros2 launch rv2aj_web web.launch.py`, then open `http://<this-pc>:8080` with the password printed in the terminal |
| Command the real robot from a browser | `ros2 launch rv2aj_web web.launch.py hardware:=real port:=/dev/ttyUSB0` (CR1 on AUTO (Ext.), pendant on DISABLE) |
| Run an example program | In the browser: Program tab → book button → Continuous rotation, Robot dance, Pick and place or Continuous translation → **Check and preview** → **Run** (hold it on the real robot) |
| Test the driver without a robot | `ros2 run rv2aj_driver fake_cr1`, then `ros2 launch rv2aj_moveit_config moveit.launch.py hardware:=real port:=/tmp/rv2aj_fake_cr1` |

Each package's README has the details.

## How accurate is the model?

- **Link lengths** (300 / 250 / 160 / 72 mm): measured from the CAD joint axes.
- **Real-robot checks:**
  - a CR1 reading published with [ros_mitsubishi](https://github.com/alexandremstf/ros_mitsubishi) (joints 0 / 21.19 / 72.78 / – / 86.03 / 0° → X250 Y0 Z450 B180) is reproduced to under 0.5 mm by the URDF, by MoveIt and by the MELFA kinematics;
  - on this project's own robot (2026-12-01), joints 0.22 / 0.63 / 0.26 / – / 0.10 / −1.99° read X6.43 Y0.02 Z781.96 A−1.77 B0.99 on the controller, and the MELFA kinematics give the same point within 0.05 mm.
- **Serial settings:** 9600 baud, 8 data bits, even parity, 2 stop bits, confirmed on a real CR1 (Ver.K9).
- **Joint limits and speeds:** from the Mitsubishi spec.
- **Masses:** estimated (17 kg spread over the links by CAD volume).
- **Gripper:** generic; edit `rv2aj_description/config/gripper.yaml` to match yours.
- **Not yet confirmed on a real robot:**
  - the J1/J6 rotation directions and the MELFA A (roll) angle convention for larger J1 angles (checked only near J1 = 0);
  - the gripper commands (`HOPEN 1` / `HCLOSE 1`);
  - real acceleration (cycle times are best-case).

## Safety

This software can move a real industrial robot. **Use it at your own risk** (see `LICENSE`).
- **Start in mirror mode** (read-only), then command mode at low speed.
- **Keep the pendant E-stop within reach.** No STOP button in this software is an emergency stop.
- **Web interface:**
  - on the real robot it requires a typed confirmation, warns above 30 % speed and uses hold-to-move (releasing the button switches the servos off), also for step programs, which run only from a fresh check;
  - the example programs use example positions: check them against your table, gripper and surroundings, teach your own pick and place points, and keep the whole 240° sweep of the rotation example clear;
  - it serves plain HTTP, so use it only on a trusted local network.
- **MELFA text programs** are played only in simulation. Run them on the controller itself.

## Credits and third-party material

| Material | Source | Terms |
|---|---|---|
| Robot meshes (`src/rv2aj_description/meshes`) | GrabCAD "RV2AJ Mitsubishi robot - assembly model" by E. Abedloo (2014) | GrabCAD terms / author's rights, **not MIT**. See [meshes/README.md](src/rv2aj_description/meshes/README.md) |
| Example `.POS` files (`src/rv2aj_melfa/examples/themalaland`) | [TheMalaland/_Mitsubishi_Melfa_RV_2AJ](https://github.com/TheMalaland/_Mitsubishi_Melfa_RV_2AJ) | Apache-2.0 |
| three.js r170 (`src/rv2aj_web/static/vendor/three`) | three.js authors | MIT |
| Inter, IBM Plex Sans Arabic (`src/rv2aj_web/static/vendor/fonts`) | The Inter Project Authors; IBM Corp. | SIL Open Font License 1.1 (licence files next to the fonts) |
| Lucide icons (`src/rv2aj_web/static/js/icons.js`) | Lucide contributors | ISC |

The CR1 serial protocol and kinematics also draw on:
- [alexandremstf/ros_mitsubishi](https://github.com/alexandremstf/ros_mitsubishi);
- A. Talvoja, *Integration of industrial manipulators and mobile robots with ROS* (TalTech, 2021);
- J. S. Solano Criollo, *Control del movimiento remoto del brazo robótico Mitsubishi usando ROS a través de la web* (UPS Cuenca, 2023).

Mitsubishi, MELFA and RV-2AJ are trademarks of Mitsubishi Electric Corporation. This project is not affiliated with or endorsed by Mitsubishi Electric.

## Licence

The project's own code is under the [MIT licence](LICENSE). Third-party material keeps its own terms, as listed above.
