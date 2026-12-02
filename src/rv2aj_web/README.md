# rv2aj_web

Watch and command the RV-2AJ digital twin from a web browser on any device of your network.

```bash
cd ~/projects_ws/digital_twin_rv-2aj && source install/setup.bash
ros2 launch rv2aj_web web.launch.py                                    # fake hardware
ros2 launch rv2aj_web web.launch.py hardware:=gz                       # Gazebo physics (headless)
ros2 launch rv2aj_web web.launch.py hardware:=real port:=/dev/ttyUSB0  # the real robot
ros2 launch rv2aj_web web.launch.py hardware:=none                     # web server only
```

The terminal prints the address, e.g. `http://<this-pc-ip>:8080`, and the password.
- **Password:** generated on first start and saved in `~/.config/rv2aj_web/password`. Set your own with `password:=...` or by editing that file.
- **Firewall:** if other devices can't connect, allow the port, e.g. `sudo ufw allow 8080/tcp`.

## The page

Light and dark themes (the moon / sun button) and three languages: English, French and Arabic,
with a full right-to-left layout. Both choices are remembered by the browser.

The previous page (before the 2026-12-02 redesign) is kept as a backup in [static/legacy/](static/legacy/)
and still works: open `http://<this-pc-ip>:8080/legacy/`. It talks to the same server, so the same
safety rules apply; it has no step programs, themes or languages.

**Top bar:**
- **Status:** connection, mode (`Simulation`, `Mirror, watch only`, `Real robot`), MoveIt, and readiness (ready, watching, planning, moving, running a program, servo off, no joint data).
- **Speed:** default 50 % in simulation and 10 % on the real robot, up to 100 %. On the real robot the slider turns amber and a warning shows above 30 %.
- **Servo ON / Reset alarm** (real robot only), **Take / Release control** (one browser at a time), **STOP**.

**3D view:**
- **Robot:** the live robot. **Preview:** a transparent blue robot with its tool path. **Workspace map:** on the floor when requested.
- **Program waypoints** are labelled spheres; click one to select its step.
- **Views:** 3D, Front, Side, Top. The strip at the bottom shows tool X Y Z A B (MELFA conventions), joints, gripper and the current job.
- On the real robot the view gets an amber frame and an E-stop reminder.

**Tabs:**

| Tab | What it does |
|---|---|
| Jog | One track per joint: the tick is where the joint is now, the thumb is the target, and the fill between them is the travel the next Move makes. ± steps (1/5/10°), reset to 0°, copy the current position. **Preview** plans a collision-free path, **Move** runs it |
| Move | Flange to an X/Y/Z point (mm), optionally with the tool straight down; named poses Home / Ready |
| Gripper | Open / Close (real robot: `HOPEN 1` / `HCLOSE 1`); shows what the controller answered |
| Program | **Steps:** build a program from waypoints, gripper open / close and waits (see below). **MELFA text:** open or paste a MELFA program / `.POS` file, check it line by line, preview it, play it in simulation |
| Workspace | Tool-down working area at a height, coloured by pick-and-place cycle time; click two points for the cycle time between them |
| Log | Driver and controller messages, your commands and their results, with time and severity; filter warnings / errors |

### Programs built from steps

- **Add step:** a waypoint at the current position or at the Jog target, open gripper, close gripper, or wait. A new step goes after the selected one, or at the end.
- **Edit** a selected step: name, path (**Joint**: fastest; **Straight**: a straight tool line, for approaching or lifting a part), the five joint angles, or X/Y/Z with the tool pointing down. Reorder by dragging the handle or with the arrows (Alt+↑/↓), delete with the bin.
- **Check and preview:** the server plans the whole program from where the robot is now: joint ranges, reach, straight lines, collisions (with the floor height if given), and timing at the current speed. Problems show on their step; the preview plays in 3D.
- **Run:** in simulation, press **Run**. On the real robot, **hold** the button for the whole run. Each step is marked running / done / stopped / failed as the server reports it.
- **Files:** the program is kept in the browser; **Save** writes a `.rv2aj.json` file, **Open** reads one back, **Export** writes a MELFA BASIC IV program (`.mb4`) to check and run on the controller.
- **Start at** runs the program from a later step.
- **Repeat:** 1, 2, 3, 5, 10 or 25 cycles, or **until stopped**. The check plans the first cycle and the next one (from where the first ends); every later cycle is the same. Statuses restart each cycle, and the progress shows `Cycle n: step i of m`.

### Example programs

The book button (and the empty program) opens four examples, from [static/examples.json](static/examples.json). Each move is one controller `MOV`, so the arm moves continuously through it:

| Example | What it does | Repeat |
|---|---|---|
| Continuous rotation | Shoulder (J2) inclined at 30°, the base (J1) sweeps −120° ↔ +120° | until stopped |
| Robot dance | Whole-arm moves: sway left, bow, sway right, reach up, wrist turn ±90° | until stopped |
| Pick and place | Open, approach above, straight down, close, lift, carry, straight down, open, retreat, Ready | once |
| Continuous translation | The tool slides 240 mm sideways (Y −120 ↔ +120 at X 250, Z 300) and back without turning | until stopped |

- **About "unstopped":** the arm never stops inside a move, but it settles for a moment at each waypoint, because the PC sends one statement at a time over the serial line and the controller can only blend moves (`CNT`) inside a program it runs itself. The examples therefore use as few, as long moves as possible; a direction change stops anyway.
- **Translation:** made of joint moves between two tool-down points, so the tool keeps exactly the same orientation and never stops, but its path bows up to about 27 mm from a straight line. Switch the steps to **Straight** for an exact line; on the real robot that line is then sent as several short moves with brief stops.
- **Positions are examples:** check them against your table, gripper and surroundings before a real run, and teach your own pick and place points. The rotation sweeps 240° around the base: keep that whole area clear. Start at a low speed.
- A test checks that every example plans without errors from Home and Ready, that every move is sent as one `MOV`, and that the flange stays at least 190 mm above the base.

## Safety (enforced by the server, not by the page)

- **Password** for everything.
- **One controller at a time.** If the controlling browser disconnects during a real move, the robot is stopped.
- **Preview first.** Nothing moves without one, and a preview expires if the robot moves or 2 minutes pass.
- **Real robot:**
  - Taking control needs typing `REAL` after a checklist.
  - Above 30 % speed a warning is shown: the arm moves fast, so keep the area clear.
  - Moves are **hold-to-move**: the browser must keep reporting that the button is held. If it stops (button released, tab hidden, network lost), the server **switches the servos off first**, which is the only immediate stop over the serial line, then cancels the motion. Press **Servo ON** to continue.
- **STOP** cancels the motion, and on the real robot also switches the servos off. **It is not an emergency stop:** keep the pendant E-stop within reach.
- **Step programs on the real robot** run only:
  - from this browser's latest check, at most 2 minutes old, with no errors and collisions checked;
  - from the pose and at the speed they were checked at, in the same mode;
  - while the Run button is held, with the same hold-to-move rule as single moves (release = servos off, then cancel);
  - once per check: run again only after a new check.
  A step that fails (for example the controller refuses a move) stops the program there. A repeating
  program stops the same way: release, STOP, or the controlling browser disconnecting (in simulation too).
- **Straight steps on the real robot** are sent by the driver as short joint moves with brief stops (the serial driver moves with `MOV`), so the line is approximated.
- **MELFA text programs never play on the real robot from here.** Run them on the controller and watch in `MIRROR` mode, or build them as steps.
- **Exposed to the network:** only the page, the robot meshes and one WebSocket. No raw ROS access (unlike rosbridge).
- **Plain HTTP.** Use it on a trusted lab network only, never exposed to the internet.

## How it's built

- **Server** ([app.py](rv2aj_web/app.py)): a ROS 2 node plus a standard-library HTTP/WebSocket server ([ws_server.py](rv2aj_web/ws_server.py)). There's nothing to install.
- **Robot geometry and link poses** ([robot_model.py](rv2aj_web/robot_model.py)): read from `/robot_description` and computed on the server. The page just places the meshes.
- **Motion:** MoveIt (`/move_action` plan-only, then `/execute_trajectory`), and the controllers' gripper action.
- **Programs and workspace:** `rv2aj_melfa` (the same checks as `melfa_run` and `workspace_map`). Step programs are turned into MELFA by [sequence.py](rv2aj_web/sequence.py), planned with the same planner, and run through the arm and gripper actions.
- **Page** ([static/](static/)): plain HTML/CSS/JS modules, no build step. [js/main.js](static/js/main.js) wires the modules: `header`, `motion` (preview → move), one module per tab in `js/panels/`, `viewer` (three.js), `i18n` + `locales/` (en, fr, ar), `theme`. Design tokens for both themes are in [css/tokens.css](static/css/tokens.css).
- **Offline:** three.js r170 (MIT), the fonts Inter and IBM Plex Sans Arabic (SIL OFL 1.1) and Lucide icons (ISC) are stored in the package (`static/vendor`, `static/js/icons.js`).

## Tests

```bash
cd src/rv2aj_web && python3 -m pytest test/
```

The unit tests cover link poses against the real controller reading, the mimic finger, the file whitelist (no path traversal), WebSocket framing, and step programs (validation, step ↔ segment order including a gripper action at the end, speed, errors on the right step, MELFA export that plans back to the same joints).

The redesigned page was tested on 2026-12-02 in headless Chromium against simulation and the fake CR1 in real-robot mode: jog preview and move, a 7-step program (gripper, joint and straight waypoints, wait, gripper at the end) checked and run in order; on the real-robot path, releasing Run after 1.2 s switched the servos off and stopped the program at the running step within about 0.6 s, and holding it ran all steps; light / dark, English / French / Arabic and a phone-sized screen, with no console errors.

The full stack was also tested on 2026-11-29: in simulation and on the fake CR1 with a scripted WebSocket client, and in headless Firefox, which logged in, previewed, moved, checked a program and showed the workspace map, with no console errors.
