"""Week4 streaming protocol; P/I decoder adapted from codingday3/new/member1/pc.

P, I and N have independent sequence spaces. Diagnostic fields remain raw strings so
firmware can extend its diagnostic schema without breaking navigation display.
"""
from __future__ import annotations

from dataclasses import dataclass
import re

U32_MAX = (1 << 32) - 1
I32_MIN, I32_MAX = -(1 << 31), (1 << 31) - 1
MAZE_CELL_M = 0.7
MAZE_GRID_CELLS = 5
MAZE_HEADINGS = ('N', 'E', 'S', 'W')
_HEADING_ALIASES = {
    'N': 'N', '90': 'N',
    'E': 'E', '0': 'E',
    'S': 'S', '-90': 'S', '270': 'S',
    'W': 'W', '180': 'W', '-180': 'W',
}
_UINT = re.compile(rb"[0-9]{1,10}\Z")
_INT = re.compile(rb"-?[0-9]{1,10}\Z")
_DIFF_TOK = re.compile(rb"([0-9]{1,3}):([0-9]{1,3})(?:\+([0-9]{1,3}))?([#.?])\Z")


@dataclass(frozen=True)
class Point:
    seq: int
    ms: int
    angle_cdeg: int
    distance_mm: int
    quality: int
    new_scan: bool


@dataclass(frozen=True)
class Imu:
    seq: int
    ms: int
    heading_cdeg: int
    gz_cdps: int


def _number(token: bytes, low: int, high: int, signed: bool = False) -> int:
    if not (_INT if signed else _UINT).fullmatch(token):
        raise ValueError("invalid integer")
    value = int(token)
    if not low <= value <= high:
        raise ValueError("integer out of range")
    return value


@dataclass(frozen=True)
class Navigation:
    seq: int
    ms: int
    cmd_id: int
    state: str
    x_mm: int
    y_mm: int
    theta_mrad: int
    target_x_mm: int
    target_y_mm: int
    waypoint: int
    fault: int


@dataclass(frozen=True)
class Ack:
    cmd_id: int
    status: str
    reason: str


@dataclass(frozen=True)
class Diagnostic:
    kind: str
    fields: tuple[str, ...]


def cell_to_metres(gx: int, gy: int) -> tuple[float, float]:
    """Convert standard 5x5 maze cell (0..4, 0..4) to cell-centre metres."""
    if not (isinstance(gx, int) and isinstance(gy, int) and
            not isinstance(gx, bool) and not isinstance(gy, bool) and
            0 <= gx < MAZE_GRID_CELLS and 0 <= gy < MAZE_GRID_CELLS):
        raise ValueError('Maze cell coordinates must be integers 0..4')
    return round((gx + 0.5) * MAZE_CELL_M, 6), round((gy + 0.5) * MAZE_CELL_M, 6)


def parse_cell(text: str) -> tuple[int, int]:
    """Parse 'gx,gy' standard 5x5 maze coordinates (integers 0..4)."""
    normalized = text.replace('，', ',')
    parts = [p.strip() for p in normalized.strip().split(',')]
    if len(parts) != 2 or not all(p.isdigit() and len(p) == 1 for p in parts):
        raise ValueError('Use integer maze cell gx,gy (0..4)')
    gx, gy = int(parts[0]), int(parts[1])
    cell_to_metres(gx, gy)
    return gx, gy


def command(text: str) -> bytes:
    """Encode the firmware command grammar; coordinates are metres (START uses 0..4 cells)."""
    import math
    if '\n' in text or '\r' in text:
        raise ValueError('one command at a time')
    parts = [p.strip() for p in text.replace('，', ',').strip().upper().split(',')]
    if len(parts)==2 and parts[0]=='SPEED':
        speed=float(parts[1])
        if not 0.08<=speed<=0.40:
            raise ValueError('Speed must be 0.08 to 0.40 m/s')
        return f'SPEED,{speed:.3f}\n'.encode('ascii')
    if parts in (['STOP'], ['RESET'], ['RETURN'], ['CAL?']):
        return (parts[0] + '\n').encode('ascii')
    if parts == ['CAL', 'OFF']:
        return b'CAL,OFF\n'
    if len(parts) == 3 and parts[0] == 'CAL':
        left, right = map(float, parts[1:])
        if all(0.0001 <= duty <= 0.4 for duty in (left, right)):
            return f'CAL,{left:.4f},{right:.4f}\n'.encode('ascii')
    if parts[0] == 'START' and len(parts) in (3, 4):
        if not (parts[1].isdigit() and len(parts[1]) == 1 and
                parts[2].isdigit() and len(parts[2]) == 1):
            raise ValueError('START cell coordinates must be integers 0..4')
        gx, gy = int(parts[1]), int(parts[2])
        cell_to_metres(gx, gy)
        heading = _HEADING_ALIASES.get(parts[3], None) if len(parts) == 4 else 'N'
        if heading is None:
            raise ValueError('START heading must be N, E, S, W (or 90, 0, -90, 180)')
        return f'START,{gx},{gy},{heading}\n'.encode('ascii')
    if len(parts) == 3 and parts[0] in ('GOTO', 'MAZE', 'ROUND'):
        x, y = float(parts[1]), float(parts[2])
        if math.isfinite(x) and math.isfinite(y) and abs(x) <= 5 and abs(y) <= 5:
            return f'{parts[0]},{x:.6f},{y:.6f}\n'.encode('ascii')
    raise ValueError('use START,gx,gy[,N|E|S|W], MAZE,x,y, ROUND,x,y, RETURN, GOTO,x,y, STOP or RESET')


def parse_line(line: bytes) -> Point | Imu | Navigation | Ack | Diagnostic:
    """Parse one line without LF. Reject whitespace, non-ASCII and bad ranges."""
    parts = line.split(b",")
    if any(byte < 32 or byte > 126 for byte in line):
        raise ValueError('non printable frame')
    if len(parts) == 12 and parts[0] == b'N':
        state = parts[4].decode('ascii')
        if state not in ('IDLE', 'PLANNING', 'TRACKING', 'ARRIVED', 'STOPPED', 'FAULT'):
            raise ValueError('unknown navigation state')
        return Navigation(*[_number(p, 0, U32_MAX) for p in parts[1:4]], state,
                          *[_number(p, I32_MIN, I32_MAX, True) for p in parts[5:10]],
                          _number(parts[10], 0, 65535), _number(parts[11], 0, U32_MAX))
    if len(parts) == 4 and parts[0] == b'A' and parts[2] and parts[3]:
        return Ack(_number(parts[1], 0, U32_MAX), parts[2].decode(), parts[3].decode())
    if len(parts) in (6,9) and parts[0]==b'M':
        _number(parts[1],0,U32_MAX)
        width=49
        if len(parts)==9:
            _number(parts[5],1,1000)  # millimetres per cell
            center=_number(parts[6],1,127)
            width=2*center+1
            _number(parts[7],0,U32_MAX)  # source scan age, U32_MAX means no scan
        _number(parts[2],0,width-1)
        for offset in parts[3:5]: _number(offset,I32_MIN,I32_MAX,True)
        if len(parts[-1])!=width or any(c not in b'#.?' for c in parts[-1]):
            raise ValueError('invalid occupancy row')
        return Diagnostic('M',tuple(p.decode() for p in parts[1:]))
    if len(parts)==8 and parts[0]==b'U':
        _number(parts[1],0,U32_MAX)
        for offset in parts[2:4]: _number(offset,I32_MIN,I32_MAX,True)
        _number(parts[4],1,1000)  # millimetres per cell
        center=_number(parts[5],1,127)
        width=2*center+1
        _number(parts[6],0,U32_MAX)
        if not parts[7]:
            raise ValueError('empty incremental map update')
        for tok in parts[7].split(b';'):
            m=_DIFF_TOK.fullmatch(tok)
            if not m:
                raise ValueError('invalid incremental map token')
            row=int(m.group(1)); col=int(m.group(2))
            run=int(m.group(3)) if m.group(3) else 1
            if row>=width or col>=width or run<1 or col+run>width:
                raise ValueError('incremental map token out of bounds')
        return Diagnostic('U',tuple(p.decode() for p in parts[1:]))
    if len(parts) >= 2 and parts[0] in (b'D', b'T', b'B', b'S', b'Q'):
        return Diagnostic(parts[0].decode(), tuple(p.decode() for p in parts[1:]))
    if len(parts) == 7 and parts[0] == b"P":
        return Point(_number(parts[1], 0, U32_MAX), _number(parts[2], 0, U32_MAX),
                     _number(parts[3], 0, 35999), _number(parts[4], 0, U32_MAX),
                     _number(parts[5], 0, 63), bool(_number(parts[6], 0, 1)))
    if len(parts) == 5 and parts[0] == b"I":
        return Imu(_number(parts[1], 0, U32_MAX), _number(parts[2], 0, U32_MAX),
                   _number(parts[3], -18000, 18000, True),
                   _number(parts[4], I32_MIN, I32_MAX, True))
    raise ValueError("unknown frame or wrong field count")


class StreamDecoder:
    """A bounded incremental decoder. Oversized lines are discarded through LF."""
    def __init__(self, max_line: int = 512):
        if max_line < 1:
            raise ValueError('max_line must be positive')
        self.max_line = max_line
        self.buffer = bytearray()
        self.discarding = False
        self.bad_lines = 0

    def feed(self, data: bytes) -> list[Point | Imu]:
        frames: list[Point | Imu] = []
        for byte in data:
            if self.discarding:
                if byte == 10:
                    self.discarding = False
                continue
            if byte == 10:
                try:
                    frames.append(parse_line(bytes(self.buffer)))
                except ValueError:
                    self.bad_lines += 1
                self.buffer.clear()
            elif len(self.buffer) >= self.max_line:
                self.bad_lines += 1
                self.buffer.clear()
                self.discarding = True
            else:
                self.buffer.append(byte)
        return frames

    def reset_partial(self) -> None:
        self.buffer.clear()
        self.discarding = False


class SequenceTracker:
    """Count forward gaps without mistaking duplicates or reordering for loss."""
    def __init__(self):
        self.last: int | None = None
        self.missing = 0
        self.duplicates = 0
        self.out_of_order = 0

    def observe(self, seq: int) -> bool:
        if self.last is None:
            self.last = seq
            return True
        delta = (seq - self.last) & U32_MAX
        if delta == 0:
            self.duplicates += 1
            return False
        if delta >= (1 << 31):
            self.out_of_order += 1
            return False
        self.missing += delta - 1
        self.last = seq
        return True

    def reset_connection(self) -> None:
        self.last = None


def cartesian(angle_cdeg: int, distance_mm: int) -> tuple[float, float]:
    """Return x and y in metres, 0 degrees = +x, 90 degrees = +y."""
    from math import cos, sin, radians
    angle = radians(angle_cdeg / 100.0)
    distance = distance_mm / 1000.0
    return distance * cos(angle), distance * sin(angle)


def radar_world_axes(angle_cdeg: int, distance_mm: int, heading_rad: float) -> tuple[float, float]:
    """Keep the radar at the origin and express C1 points in the map's axes."""
    from math import cos, sin
    forward, right = cartesian(angle_cdeg, distance_mm)
    c, s = cos(heading_rad), sin(heading_rad)
    return forward*c + right*s, forward*s - right*c
