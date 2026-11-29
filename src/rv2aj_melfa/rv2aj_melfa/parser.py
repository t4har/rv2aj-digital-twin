"""Parser for the subset of MELFA BASIC IV used to program the RV-2AJ (no ROS needed).

Accepts, line by line and case-insensitively:
  * MELFA BASIC programs, optionally with line numbers:   10 MOV P1
  * position files:                                       DEF POS P1=(x,y,z,a,b,c)(6,0)
  * serial command scripts (what PC tools send):           1;1;EXECP1=(x,y,z,a,b,,0.00)(6,0)
                                                           1;1;EXECMOV P1

Supported statements
  P1=(x,y,z,a,b[,c...])[(fl1,fl2)]   DEF POS P1=...      Cartesian position (mm, deg)
  J1=(j1,j2,j3,j4,j5,j6[,...])        DEF JNT J1=...      joint position (deg; J4 ignored)
  MOV <pos>[, d]       joint-interpolated move (d: approach offset along the tool axis, mm)
  MVS <pos>[, d]       straight-line move
  OVRD n | OVRD=n      overall speed override (%)
  JOVRD n              joint speed override (%)
  SPD n                straight-line speed (mm/s)
  HOPEN n / HCLOSE n   open / close hand n
  DLY t                wait t seconds
  END / HLT            stop
Ignored (no effect on motion): CNTLON, CNTLOFF, SRVON, SRVOFF, SERVO ON/OFF, OPEN=..., RSTALRM,
  M_OUT(n)=v, comments (' or REM), labels (*NAME).
Anything else (GOTO, IF, FOR, arithmetic on positions, ...) is reported as unsupported.
"""
import re
from dataclasses import dataclass, field

_NUM_LIST = r'\(([^)]*)\)'
_POS_LITERAL = re.compile(r'^' + _NUM_LIST + r'(?:\s*' + _NUM_LIST + r')?$')
_ASSIGN = re.compile(r'^(?:DEF\s+(POS|JNT)\s+)?([PJ][A-Z0-9_]*)\s*=\s*(\(.*)$', re.I)
_MOVE = re.compile(r'^(MOV|MVS)\s+([PJ][A-Z0-9_]*)\s*(?:,\s*([-+]?[0-9.]+))?\s*$', re.I)
_IGNORED = re.compile(r'^(CNTLON|CNTLOFF|SRVON|SRVOFF|SERVO\s+(ON|OFF)|OPEN=.*|RSTALRM|STATE|M_OUT\s*\(.*|'
                      r'BASE\s.*|TOOL\s.*)$', re.I)


class MelfaSyntaxError(Exception):
    pass


@dataclass
class Statement:
    kind: str            # pos, jnt (assignments), mov, mvs, ovrd, jovrd, spd, hand, dly, end, unsupported
    line: int
    text: str
    target: str = ''     # position variable for mov/mvs
    offset: float = 0.0  # approach distance for mov/mvs (mm)
    value: float = 0.0   # override %, speed, delay s, hand number
    close: bool = False  # for hand
    data: tuple = ()     # pos: (x, y, z, a, b, fl1, fl2); jnt: (j1, j2, j3, j5, j6)
    number: str = ''     # MELFA program line number ("40"), if the line had one

    @property
    def where(self):
        return f'{self.line} ({self.number})' if self.number else str(self.line)


@dataclass
class Program:
    positions: dict = field(default_factory=dict)   # name -> last assigned (x, y, z, a, b, fl1, fl2)
    joints: dict = field(default_factory=dict)      # name -> last assigned (j1, j2, j3, j5, j6)
    statements: list = field(default_factory=list)
    ignored: list = field(default_factory=list)     # (line, text)


def _numbers(text):
    """'1, 2,,3.5' -> [1.0, 2.0, None, 3.5]"""
    return [float(v) if v.strip() else None for v in text.split(',')]


def _normalise(raw):
    s = raw.strip().strip('\x1a')
    if not s:
        return '', ''
    s = re.sub(r'^\d+\s*;\s*\d+\s*;', '', s)            # serial prefix "1;1;"
    m = re.match(r'^(\d+)\s+', s)                         # program line number "10 "
    number = m.group(1) if m else ''
    s = s[m.end():] if m else s
    if s.upper().startswith('EXEC'):
        s = s[4:]
    if s.startswith("'") or s.upper().startswith('REM') or s.startswith('*'):
        return '', ''
    return s.split("'", 1)[0].strip(), number


def parse(text, program=None, source='<text>'):
    prog = program or Program()
    for lineno, raw in enumerate(text.splitlines(), start=1):
        s, number = _normalise(raw)
        if not s:
            continue
        start = len(prog.statements)
        where = f'{source}:{lineno}'
        m = _ASSIGN.match(s)
        if m:
            kind, name, value = (m.group(1) or '').upper(), m.group(2).upper(), m.group(3).replace(' ', '')
            lit = _POS_LITERAL.match(value)
            if not lit:
                raise MelfaSyntaxError(f'{where}: cannot read position value {value!r}')
            nums = _numbers(lit.group(1))
            flags = _numbers(lit.group(2)) if lit.group(2) else [6.0, 0.0]
            if kind == 'JNT' or (not kind and name.startswith('J')):
                if len(nums) < 6 or any(v is None for v in nums[:6]):
                    raise MelfaSyntaxError(f'{where}: joint position needs 6 values: {value!r}')
                j1, j2, j3, _j4, j5, j6 = nums[:6]
                prog.joints[name] = (j1, j2, j3, j5, j6)
                prog.statements.append(Statement('jnt', lineno, s, target=name, data=prog.joints[name]))
            else:
                if len(nums) < 5 or any(v is None for v in nums[:5]):
                    raise MelfaSyntaxError(f'{where}: position needs X,Y,Z,A,B: {value!r}')
                prog.positions[name] = tuple(nums[:5]) + (int(flags[0] or 0), int(flags[1] or 0))
                # an assignment runs in order: a program may redefine P1 before each MOV P1
                prog.statements.append(Statement('pos', lineno, s, target=name, data=prog.positions[name]))
            _tag(prog, start, number)
            continue
        m = _MOVE.match(s)
        if m:
            prog.statements.append(Statement(m.group(1).lower(), lineno, s, target=m.group(2).upper(),
                                             offset=float(m.group(3) or 0.0)))
            _tag(prog, start, number)
            continue
        word, _, rest = s.replace('=', ' ', 1).partition(' ')
        word, rest = word.upper(), rest.strip()
        try:
            if word in ('OVRD', 'JOVRD', 'SPD'):
                prog.statements.append(Statement(word.lower(), lineno, s, value=float(rest)))
            elif word in ('HOPEN', 'HCLOSE'):
                prog.statements.append(Statement('hand', lineno, s, value=float(rest or 1),
                                                 close=word == 'HCLOSE'))
            elif word == 'DLY':
                prog.statements.append(Statement('dly', lineno, s, value=float(rest)))
            elif word in ('END', 'HLT'):
                prog.statements.append(Statement('end', lineno, s))
            elif _IGNORED.match(s):
                prog.ignored.append((lineno, s))
            else:
                prog.statements.append(Statement('unsupported', lineno, s))
        except ValueError:
            raise MelfaSyntaxError(f'{where}: bad number in {s!r}')
        _tag(prog, start, number)
    return prog


def _tag(prog, start, number):
    for st in prog.statements[start:]:
        st.number = number


def parse_files(paths):
    prog = Program()
    for path in paths:
        with open(path, encoding='ascii', errors='replace') as f:
            parse(f.read(), prog, source=path)
    return prog
