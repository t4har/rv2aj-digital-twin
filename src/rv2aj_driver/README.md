# rv2aj_driver

Connects the digital twin to the real RV-2AJ through the CR1 controller's RS-232 port.
It includes a **fake CR1** for testing without the robot.

## Modes

| Mode | What it does | Moves the robot? |
|---|---|---|
| `mirror` (default) | Polls `JPOSF` and publishes `/joint_states`, so the twin follows the real arm | **No.** It never takes operation rights. |
| `command` | Also provides `arm_controller/follow_joint_trajectory` and `gripper_controller/gripper_cmd` (both used by MoveIt), plus services `~/servo`, `~/reset_alarm` and `~/gripper` | Yes |

The CR1 can't stream setpoints fast enough over 9600 baud. So a trajectory runs as MOV commands:
- **One move:** if the planned path is a straight line in joint space (within `single_move_tolerance_deg`, 2° by default), it runs as a **single MOV, without stopping**. This is the usual case for point-to-point moves.
- **Waypoints:** otherwise (for example a straight-line Cartesian descent), a point is kept each time any joint has moved 15°, and the robot stops briefly at each one.
- **Speed:** the JOVRD override is set to match the planned timing, capped at `max_speed_percent` (100 % by default, so the planned speed is used).
- **Gripper:** commands become `HOPEN 1` / `HCLOSE 1`. The hand is open/closed only and has no sensor, so the driver waits `gripper_time` and then reports the commanded state. If your hand is switched by outputs instead (e.g. `M_OUT`), that part needs adapting.
- **Cancelling** a trajectory stops it after the current MOV. **The E-stop is the only real stop.**

## Without the robot (fake controller)

```bash
# terminal 1
ros2 run rv2aj_driver fake_cr1                       # virtual port /tmp/rv2aj_fake_cr1

# terminal 2: the twin mirrors the fake robot
ros2 launch rv2aj_driver robot.launch.py port:=/tmp/rv2aj_fake_cr1

# ...or MoveIt drives the fake robot
ros2 launch rv2aj_moveit_config moveit.launch.py hardware:=real port:=/tmp/rv2aj_fake_cr1
ros2 run rv2aj_moveit_config move_to_point.py 0.25 0.0 0.45 --down   # terminal 3
```

The fake checks operation rights, servo state and joint limits. It moves at the spec speeds times JOVRD and delays replies like a 9600 baud line. It doesn't model acceleration ramps, the pendant override or the real error-code numbers.

## On the real robot: first session checklist

1. **Serial access:** `sudo usermod -aG dialout $USER`, then log out and back in. Plug in the cable and find the port with `ls /dev/ttyUSB*`.
2. **Serial settings:** put the controller's baud rate, parity and stop bits in `config/driver.yaml`. The two previous RV-2AJ projects disagree on parity (EVEN vs NONE). If you get `no reply` errors, try the other one.
3. **Mirror first:** run `ros2 launch rv2aj_driver robot.launch.py port:=/dev/ttyUSB0`. Jog each joint from the pendant and check the twin moves the same way. This also settles the open J1 and J6 sign question in `rv2aj_description/README.md`. Set `cartesian_every: 5` to publish the controller's own tool position on `/rv2aj_driver/tool_position` and compare it with the twin's `tool0`.
4. **Command mode,** with someone at the E-stop and the pendant override low:
   `ros2 launch rv2aj_moveit_config moveit.launch.py hardware:=real port:=/dev/ttyUSB0`.
   Start with small moves near the current pose.
5. **If MOV is refused,** the controller may need the position variable declared. Change `position_variable` or check the error code in the controller manual.

## Things only the real controller can confirm

- **Reply terminator:** CR assumed. LF also works, and a missing terminator falls back to a timeout.
- **`OPEN=NARCUSR` and operation rights:** whether they're needed and accepted on your firmware.
- **Whether `EXECMOV` returns at once or when the move ends.** The driver handles both, because it waits for the polled position.
- **Error-code meanings:** the fake uses made-up numbers.
