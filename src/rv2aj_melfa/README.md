# rv2aj_melfa

Check and play **MELFA BASIC programs and position files** on the RV-2AJ digital twin before running them on the robot.

```bash
cd ~/projects_ws/digital_twin_rv-2aj && source install/setup.bash
ros2 launch rv2aj_moveit_config moveit.launch.py            # the twin (add hardware:=gz for Gazebo)

EX=install/rv2aj_melfa/share/rv2aj_melfa/examples
ros2 run rv2aj_melfa melfa_run $EX/pick_place.mb4 --check --floor 0   # report + RViz preview, nothing moves
ros2 run rv2aj_melfa melfa_run $EX/pick_place.mb4 --floor 0           # check, then play it
ros2 run rv2aj_melfa melfa_run positions.POS program.mb4              # several files, read in order
```

In RViz, the preview appears in the MotionPlanning display under *Planned Path* (topic `/display_planned_path`).

## What it reads

All three formats used with the RV-2AJ, mixed freely:

| Format | Example |
|---|---|
| MELFA BASIC program (line numbers optional) | `60 MOV PPICK,-60` |
| Position file | `DEF POS P1=(-11.06,-228.23,333.95,201.45,180.14,0.00)(6,0)` |
| Serial command script (what PC tools send) | `1;1;EXECP1=(-56.6,-278.78,335.53,-4.88,176.48,,0.00)(6,0)` |

**Statements it runs:**
- **Positions:** `P..=` / `DEF POS` and `J..=` / `DEF JNT`, assigned in program order.
- **Moves:** `MOV`, `MVS`, and `MOV P1,-50` (approach offset along the tool axis).
- **Speed:** `OVRD`, `JOVRD`, `SPD`.
- **Gripper and timing:** `HOPEN`, `HCLOSE`, `DLY`, `END`/`HLT`.

**Ignored, because they don't affect motion:** `CNTLON`/`CNTLOFF`, `SRVON`/`SRVOFF`, `OPEN=`, `RSTALRM`, `M_OUT`, comments and labels.

**Reported as unsupported and skipped:** program flow and expressions (`GOTO`, `GOSUB`, `IF`, `FOR`, `P1+P2`, ...).

## What it checks

For each program line, with file and MELFA line numbers, e.g. `line 5 (40)`:
- positions out of reach;
- joints outside their range;
- `MVS` straight lines that leave the workspace or need a joint flip;
- undefined positions;
- collisions, when MoveIt is running: self-collision, plus the floor/table with `--floor Z_MM`, plus anything else in MoveIt's planning scene.

It also gives an estimated cycle time from the spec joint speeds × `OVRD`/`JOVRD`, and `SPD` for `MVS`. There are no acceleration ramps, so the real robot is slower.

`examples/crash.mb4` shows every kind of finding.

## How positions become joint angles

[kinematics.py](rv2aj_melfa/kinematics.py) solves the RV-2AJ in closed form, in MELFA conventions (mm, degrees, flange point):
- B = J2 + J3 + J5, where 180 means the tool points straight down;
- A = J1·cos(B) + J6, following TheMalaland's MATLAB code;
- structure flag `(6,0)` = right / above (elbow up).

It reproduces the real controller reading (joints 0/21.19/72.78/86.03/0 give X250 Y0 Z450 A0 B180). **The sign of A (roll) with J1 ≠ 0 is not confirmed on the real robot yet:** compare a `PPOSF` reading in mirror mode once you have the robot.

## Not for the real robot

`melfa_run` plays programs only on the simulated controllers. When `rv2aj_driver` is running it refuses, unless you pass `--allow-real`.

To run a program for real, load it on the CR1 controller as usual. Then watch the real arm in the twin with `ros2 launch rv2aj_driver robot.launch.py` (mirror mode).

## Tests

```bash
cd src/rv2aj_melfa && python3 -m pytest test/
```

The tests cover:
- the real controller reading, and that IK and FK invert each other;
- parsing all three formats, plus the 8 real files in `examples/themalaland` (Apache-2.0, from TheMalaland's repo);
- ordered reassignment of positions;
- timing, straight-line accuracy and error reporting.
