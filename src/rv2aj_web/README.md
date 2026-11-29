# rv2aj_web

Watch and command the RV-2AJ digital twin from a web browser on any device of your network.

```bash
cd ~/projects_ws/digital_twin_rv-2aj && source install/setup.bash
ros2 launch rv2aj_web web.launch.py                                    # fake hardware
ros2 launch rv2aj_web web.launch.py hardware:=gz                       # Gazebo physics (headless)
ros2 launch rv2aj_web web.launch.py hardware:=real port:=/dev/ttyUSB0  # the real robot
ros2 launch rv2aj_web web.launch.py hardware:=none                     # web server only
```

The terminal prints the address, e.g. `http://192.169.0.185:8080`, and the password.
- **Password:** generated on first start and saved in `~/.config/rv2aj_web/password`. Set your own with `password:=...` or by editing that file.
- **Firewall:** if other devices can't connect, allow the port, e.g. `sudo ufw allow 8080/tcp`.

## The page

**Header:**
- **Status pills:** connection, mode, MoveIt.
- **Mode:**
  - `SIM · fake hardware` / `SIM · Gazebo`: simulation;
  - `MIRROR`: real robot, read-only;
  - `REAL`: the real robot accepts commands.
- **Speed cap:** default and maximum 50/100 % in simulation, 10/30 % on the real robot.
- **Take / Release control:** only one browser can control at a time; others can only watch.
- **STOP:** cancels the motion.

**3D view:**
- **Robot:** the live robot, shaded.
- **Preview:** a transparent blue robot showing where the arm will go, plus the planned tool path.
- **Workspace map:** shown on the floor when you request it.
- **Views:** 3D, Front, Side, Top.

**Tabs:**

| Tab | What it does |
|---|---|
| Jog | Joint sliders and ± steps; the preview robot follows the sliders. **Preview** plans a collision-free path, **Move** runs it |
| Move | Flange to an X/Y/Z point (mm), optionally with the tool straight down; named poses Home / Ready |
| Gripper | Open / Close (real robot: `HOPEN 1` / `HCLOSE 1`) |
| Program | Open or paste a MELFA program / `.POS` file. **Check** lists every problem per line (reach, joint range, collisions with the floor at the height given), **Preview** animates it, **Play** runs it in simulation |
| Workspace | Tool-down working area at a height, coloured by pick-and-place cycle time; click two points for the cycle time between them |
| Log | Driver and controller messages, errors, commands |

**Footer:** tool X Y Z A B (MELFA conventions), joint angles, gripper, current job.

## Safety (enforced by the server, not by the page)

- **Password** for everything.
- **One controller at a time.** If the controlling browser disconnects during a real move, the robot is stopped.
- **Preview first.** Nothing moves without one, and a preview expires if the robot moves or 2 minutes pass.
- **Real robot:**
  - Taking control needs typing `REAL` after a checklist.
  - The speed cap is at most 30 %.
  - Moves are **hold-to-move**: the browser must keep reporting that the button is held. If it stops (button released, tab hidden, network lost), the server **switches the servos off first**, which is the only immediate stop over the serial line, then cancels the motion. Press **Servo ON** to continue.
- **STOP** cancels the motion, and on the real robot also switches the servos off. **It is not an emergency stop:** keep the pendant E-stop within reach.
- **MELFA programs never play on the real robot from here.** Run them on the controller and watch in `MIRROR` mode.
- **Exposed to the network:** only the page, the robot meshes and one WebSocket. No raw ROS access (unlike rosbridge).
- **Plain HTTP.** Use it on a trusted lab network only, never exposed to the internet.

## How it's built

- **Server** ([app.py](rv2aj_web/app.py)): a ROS 2 node plus a standard-library HTTP/WebSocket server ([ws_server.py](rv2aj_web/ws_server.py)). There's nothing to install.
- **Robot geometry and link poses** ([robot_model.py](rv2aj_web/robot_model.py)): read from `/robot_description` and computed on the server. The page just places the meshes.
- **Motion:** MoveIt (`/move_action` plan-only, then `/execute_trajectory`), and the controllers' gripper action.
- **Programs and workspace:** `rv2aj_melfa` (the same checks as `melfa_run` and `workspace_map`).
- **Page** ([static/](static/)): plain HTML/CSS/JS with three.js r170 (MIT), stored in `static/vendor`, so it works offline.

## Tests

```bash
cd src/rv2aj_web && python3 -m pytest test/
```

The unit tests cover link poses against the real controller reading, the mimic finger, the file whitelist (no path traversal) and WebSocket framing.

The full stack was also tested on 2026-11-29: in simulation and on the fake CR1 with a scripted WebSocket client, and in headless Firefox, which logged in, previewed, moved, checked a program and showed the workspace map, with no console errors.
