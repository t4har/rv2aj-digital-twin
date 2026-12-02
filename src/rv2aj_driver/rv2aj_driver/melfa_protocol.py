"""Serial protocol for the Mitsubishi CR1 controller (RV-2AJ), no ROS needed.

Message format (from alexandremstf/ros_mitsubishi, Talvoja 2021 and TheMalaland, all of
which drove a real RV-2AJ):

    request : "<robot>;<slot>;<COMMAND>\r"        e.g. "1;1;JPOSF\r"
    reply   : "QoK<data>"  on success              e.g. "QoKJ1;0.00;J2;21.19;J3;72.78;J4;****;J5;86.03;J6;0.00;;..."
              "QeR<code>"  on error

Commands used:
    OPEN=NARCUSR        open the communication session
    CNTLON / CNTLOFF    take / release operation rights (needed to move)
    SRVON / SRVOFF      servo power
    RSTALRM             reset an alarm
    JPOSF / PPOSF       read joint (deg) / Cartesian (mm, deg) position
    EXEC<statement>     run one MELFA BASIC statement, e.g. EXECJOVRD 20, EXECMOV JTWIN
"""
import os
import time

import serial

JOINT_KEYS = ('J1', 'J2', 'J3', 'J5', 'J6')       # RV-2AJ has no J4
CARTESIAN_KEYS = ('X', 'Y', 'Z', 'A', 'B')


class MelfaError(Exception):
    """The controller answered QeR (it refused or failed the command)."""

    def __init__(self, command, code):
        super().__init__(f"controller error '{code}' for command '{command}'")
        self.command = command
        self.code = code


class MelfaProtocolError(Exception):
    """No reply, or a reply that is not QoK/QeR (wrong port, baud rate or parity?)."""


def parse_named_values(reply, keys):
    """Values that follow each key in a ';'-separated reply. '****' (unused axis) gives None."""
    tokens = reply.split(';')
    values = {}
    for i, token in enumerate(tokens[:-1]):
        key = token.strip()
        if key in keys and key not in values:
            raw = tokens[i + 1].strip()
            values[key] = None if (not raw or '*' in raw) else float(raw)
    missing = [k for k in keys if k not in values]
    if missing:
        raise MelfaProtocolError(f'reply is missing {missing}: {reply!r}')
    return values


def format_joint_position(degrees):
    """MELFA joint position literal for the RV-2AJ: (J1,J2,J3,J4,J5,J6) with J4 = 0."""
    j1, j2, j3, j5, j6 = degrees
    return '(%.2f,%.2f,%.2f,0.00,%.2f,%.2f)' % (j1, j2, j3, j5, j6)


class MelfaClient:
    def __init__(self, port, baudrate=9600, parity='E', stopbits=1, timeout=1.0,
                 robot_no=1, slot_no=1, connection=None):
        self.prefix = f'{robot_no};{slot_no};'
        self.alarm = False       # last reply said an alarm is active (lower-case 'Qok'/'Qer')
        self.timeout = timeout
        if connection is not None:     # for tests: any object with read/write/reset_input_buffer
            self.ser = connection
        else:
            if os.path.realpath(port).startswith('/dev/pts/'):
                # Virtual port (the fake controller): parity means nothing there, and Linux
                # pseudo-terminals reject PARENB with EINVAL. Real serial ports are unaffected.
                parity = 'N'
            self.ser = serial.Serial(
                port=port, baudrate=baudrate, bytesize=serial.EIGHTBITS,
                parity={'N': serial.PARITY_NONE, 'E': serial.PARITY_EVEN, 'O': serial.PARITY_ODD}[parity],
                stopbits={1: serial.STOPBITS_ONE, 2: serial.STOPBITS_TWO}[int(stopbits)],
                timeout=0.05)

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    # ---- low level -------------------------------------------------------------------
    def command(self, cmd, timeout=None):
        """Send one command and return the reply data after 'QoK'."""
        self.ser.reset_input_buffer()
        self.ser.write((self.prefix + cmd + '\r').encode('ascii'))
        reply = self._read_reply(self.timeout if timeout is None else timeout)
        # 'QoK'/'QeR' = success/failure. A lower-case last letter ('Qok'/'Qer', seen on a real
        # CR1 right after a failed move) is taken to mean the same with an alarm active.
        head = reply[:3]
        if head in ('QoK', 'Qok', 'QeR', 'Qer'):
            self.alarm = head[2].islower()
            if head.upper() == 'QOK':
                return reply[3:]
            raise MelfaError(cmd, reply[3:])
        raise MelfaProtocolError(f'unexpected reply to {cmd!r}: {reply!r}')

    def _read_reply(self, timeout):
        deadline = time.monotonic() + timeout
        buf = bytearray()
        while time.monotonic() < deadline:
            chunk = self.ser.read(256)
            if chunk:
                buf.extend(chunk)
                text = buf.decode('ascii', errors='replace').lstrip('\r\n')
                for end in ('\r', '\n'):
                    if end in text:
                        return text.split(end, 1)[0].strip()
        if buf:
            return buf.decode('ascii', errors='replace').strip()  # some firmwares omit the terminator
        raise MelfaProtocolError(f'no reply within {timeout:.1f} s (check cable, port, baud rate, parity)')

    # ---- session -----------------------------------------------------------------------
    def open_session(self):
        self.command('OPEN=NARCUSR')

    def take_control(self):
        self.command('CNTLON')

    def release_control(self):
        self.command('CNTLOFF')

    def servo(self, on):
        self.command('SRVON' if on else 'SRVOFF', timeout=max(self.timeout, 5.0))

    def reset_alarm(self):
        self.command('RSTALRM')

    # ---- reading -----------------------------------------------------------------------
    def read_joints(self):
        """Joint angles in degrees, ordered J1 J2 J3 J5 J6."""
        values = parse_named_values(self.command('JPOSF'), JOINT_KEYS)
        return [values[k] for k in JOINT_KEYS]

    def read_cartesian(self):
        """Tool position X Y Z (mm) and orientation A B (deg) as reported by the controller."""
        values = parse_named_values(self.command('PPOSF'), CARTESIAN_KEYS)
        return [values[k] for k in CARTESIAN_KEYS]

    # ---- moving ------------------------------------------------------------------------
    def set_joint_override(self, percent):
        self.command('EXECJOVRD %d' % int(round(percent)))

    def move_joints(self, degrees, variable='JCOSIROP'):
        """Start a joint-interpolated move (MELFA 'MOV'). Returns once the controller accepts it."""
        self.command('EXEC%s=%s' % (variable, format_joint_position(degrees)))
        self.command('EXECMOV %s' % variable)

    def hand(self, close, hand_no=1):
        self.command('EXEC%s %d' % ('HCLOSE' if close else 'HOPEN', hand_no))
