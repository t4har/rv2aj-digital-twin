"""A fake CR1 controller + RV-2AJ on a virtual serial port, for testing without the robot.

    ros2 run rv2aj_driver fake_cr1                       # serial port at /tmp/rv2aj_fake_cr1
    ros2 run rv2aj_driver fake_cr1 --link /tmp/cr1 --joints 0 0 90 0 0

It answers the same commands as the real controller (see melfa_protocol.py), enforces
operation rights, servo state and joint limits, and moves the joints at the spec speeds
times the JOVRD override, with all joints arriving together (MELFA joint interpolation).
It also delays replies the way a 9600 baud line would.

Not modelled: acceleration ramps, the pendant override, real error code numbers,
and the exact A/B orientation convention of PPOSF (approximation).
"""
import argparse
import math
import os
import threading
import time
import tty

JOINTS = ('J1', 'J2', 'J3', 'J5', 'J6')
LIMITS = {'J1': (-150, 150), 'J2': (-60, 120), 'J3': (-110, 120), 'J5': (-90, 90), 'J6': (-200, 200)}
MAX_SPEED = {'J1': 180, 'J2': 90, 'J3': 135, 'J5': 180, 'J6': 210}  # deg/s at 100 %


def forward_kinematics(q):
    """Tool position (mm) and approximate A, B (deg) for joint angles in degrees."""
    j1, j2, j3, j5, j6 = (math.radians(v) for v in q)
    r = 250 * math.sin(j2) + 160 * math.sin(j2 + j3) + 72 * math.sin(j2 + j3 + j5)
    z = 300 + 250 * math.cos(j2) + 160 * math.cos(j2 + j3) + 72 * math.cos(j2 + j3 + j5)
    b = math.degrees(j2 + j3 + j5)
    a = math.degrees(j1 * math.cos(j2 + j3 + j5) + j6)
    return r * math.cos(j1), r * math.sin(j1), z, a, b


class FakeRobot:
    def __init__(self, joints, baud=9600):
        self.q = list(map(float, joints))
        self.target = list(self.q)
        self.rate = [0.0] * 5          # deg/s of the current move
        self.char_time = 11.0 / baud   # 8 data + parity + start + stop bits
        self.control = False
        self.servo = False
        self.override = 100.0
        self.variables = {}
        self.hand_closed = False
        self.outputs = {}
        self.lock = threading.Lock()

    # ---- motion ------------------------------------------------------------------------
    def step(self, dt):
        with self.lock:
            for i in range(5):
                err = self.target[i] - self.q[i]
                move = self.rate[i] * dt
                self.q[i] = self.target[i] if abs(err) <= move else self.q[i] + math.copysign(move, err)

    def _start_move(self, target):
        speeds = [MAX_SPEED[j] * self.override / 100.0 for j in JOINTS]
        duration = max(abs(t - q) / v for t, q, v in zip(target, self.q, speeds))
        self.rate = [abs(t - q) / duration if duration > 0 else 0.0 for t, q in zip(target, self.q)]
        self.target = list(target)

    # ---- commands ----------------------------------------------------------------------
    def handle(self, line):
        parts = line.split(';', 2)
        if len(parts) != 3:
            return 'QeR0001'                       # bad framing
        cmd = parts[2].strip()
        with self.lock:
            return self._dispatch(cmd)

    def _dispatch(self, cmd):
        upper = cmd.upper()
        if upper.startswith('OPEN=') or upper in ('STATE',):
            return 'QoK'
        if upper == 'CNTLON':
            self.control = True
            return 'QoK'
        if upper == 'CNTLOFF':
            self.control = False
            return 'QoK'
        if upper in ('SRVON', 'SRVOFF'):
            if not self.control:
                return 'QeR0002'                   # needs operation rights
            self.servo = upper == 'SRVON'
            if not self.servo:
                self.target = list(self.q)
            return 'QoK'
        if upper == 'RSTALRM':
            return 'QoK'
        if upper == 'JPOSF':
            vals = ';'.join(f'{j};{v:.2f}' for j, v in zip(JOINTS[:3], self.q[:3]))
            vals += f';J4;****;J5;{self.q[3]:.2f};J6;{self.q[4]:.2f}'
            return f'QoK{vals};;****,****;{int(self.override)};0.00;00000000'
        if upper == 'PPOSF':
            x, y, z, a, b = forward_kinematics(self.q)
            return f'QoKX;{x:.2f};Y;{y:.2f};Z;{z:.2f};A;{a:.2f};B;{b:.2f};;6,0;{int(self.override)};0.00;00000000'
        if upper.startswith('EXEC'):
            return self._exec(cmd[4:].strip())
        return 'QeR0003'                           # unknown command

    def _exec(self, stmt):
        upper = stmt.upper()
        if not self.control:
            return 'QeR0002'
        if upper.startswith('JOVRD'):
            value = float(stmt.split()[1])
            if not 1 <= value <= 100:
                return 'QeR0004'
            self.override = value
            return 'QoK'
        if upper.startswith(('HOPEN', 'HCLOSE')):
            self.hand_closed = upper.startswith('HCLOSE')
            return 'QoK'
        if upper.startswith('M_OUT'):
            return 'QoK'
        if upper.startswith('MOV '):
            name = stmt.split()[1].upper()
            if name not in self.variables:
                return 'QeR0005'
            if not self.servo:
                return 'QeR0006'                   # servo off
            target = self.variables[name]
            for j, v in zip(JOINTS, target):
                lo, hi = LIMITS[j]
                if not lo - 1e-6 <= v <= hi + 1e-6:
                    return 'QeR0007'               # outside joint range
            self._start_move(target)
            return 'QoK'
        if '=' in stmt:                            # J-variable assignment: JNAME=(j1,j2,j3,j4,j5,j6)
            name, value = stmt.split('=', 1)
            nums = value.strip().strip('()').split(',')
            try:
                j1, j2, j3, _j4, j5, j6 = (float(n) for n in nums)
            except ValueError:
                return 'QeR0008'
            self.variables[name.strip().upper()] = [j1, j2, j3, j5, j6]
            return 'QoK'
        return 'QeR0003'


def serve(robot, master_fd, stop):
    buf = b''
    while not stop.is_set():
        try:
            data = os.read(master_fd, 1024)
        except OSError:
            time.sleep(0.01)
            continue
        buf += data
        while b'\r' in buf:
            line, buf = buf.split(b'\r', 1)
            line = line.decode('ascii', errors='replace').strip()
            if not line:
                continue
            reply = robot.handle(line) + '\r'
            # transmission time of request + reply at the configured baud rate
            time.sleep((len(line) + 1 + len(reply)) * robot.char_time)
            os.write(master_fd, reply.encode('ascii'))


def simulate(robot, stop, dt=0.01):
    while not stop.is_set():
        robot.step(dt)
        time.sleep(dt)


class FakeCR1:
    """Starts the fake controller in background threads. `port` is the device to open."""

    def __init__(self, joints=(0, 0, 90, 0, 0), link=None, baud=9600):
        self.robot = FakeRobot(joints, baud)
        self.master, slave = os.openpty()
        tty.setraw(slave)
        self._slave = slave                       # keep open so the pty stays alive
        self.port = os.ttyname(slave)
        self.link = link
        if link:
            if os.path.islink(link):
                os.unlink(link)
            os.symlink(self.port, link)
        self.stop = threading.Event()
        self.threads = [threading.Thread(target=serve, args=(self.robot, self.master, self.stop), daemon=True),
                        threading.Thread(target=simulate, args=(self.robot, self.stop), daemon=True)]
        for t in self.threads:
            t.start()

    def close(self):
        self.stop.set()
        if self.link and os.path.islink(self.link):
            os.unlink(self.link)


def main():
    ap = argparse.ArgumentParser(description='Fake Mitsubishi CR1 controller on a virtual serial port')
    ap.add_argument('--link', default='/tmp/rv2aj_fake_cr1', help='symlink to create for the port')
    ap.add_argument('--joints', nargs=5, type=float, default=[0, 0, 90, 0, 0],
                    metavar=('J1', 'J2', 'J3', 'J5', 'J6'), help='start pose in degrees')
    ap.add_argument('--baud', type=int, default=9600, help='baud rate to imitate (reply delays)')
    args, _ = ap.parse_known_args()
    fake = FakeCR1(args.joints, args.link, args.baud)
    print(f'Fake CR1 running on {fake.port} (link: {args.link}). Ctrl+C to stop.', flush=True)
    try:
        last = None
        while True:
            time.sleep(0.5)
            with fake.robot.lock:
                state = ('control ON ' if fake.robot.control else 'control off') + '  ' + \
                        ('servo ON ' if fake.robot.servo else 'servo off') + '  ' + \
                        ' '.join(f'{j}={v:7.2f}' for j, v in zip(JOINTS, fake.robot.q))
            if state != last:
                print(state, flush=True)
                last = state
    except KeyboardInterrupt:
        pass
    finally:
        fake.close()


if __name__ == '__main__':
    main()
