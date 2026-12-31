"""Shared protocol helpers for WHEELTEC C30D and LDROBOT LD14P."""
import os
import time
import struct
import fcntl
import termios
import json

TIOCMGET, TIOCMSET = 0x5415, 0x5418
TIOCM_DTR, TIOCM_RTS = 0x002, 0x004
CFG_FILE = "/root/r5a_car.cfg"

# Default runtime config (persisted to CFG_FILE on change)
DEFAULT_CFG = {
    "front_angle": 180.0,
    "front_half": 45.0,
    "stop_dist": 250.0,          # mm
    "slow_dist": 800.0,          # mm
    "avoid_wz": 280.0,           # rad/s * 1000 (轻微慢转)
    "avoid_max_turn": 1.5,       # s, 单次绕行最长转向时间
    "avoid_min_turn": 0.3,       # s, 单次绕行最短转向时间
    "clear_margin": 100.0,       # mm
    "auto_dodge": True,
    "cruise_vx": 300.0,          # mm/s
    "car_length": 300.0,         # mm, 车长（LD14P 在车顶正中心，前方需扣 150mm）
    "car_width": 220.0,          # mm, 车宽（左右各 110mm）
    "back_dist": 80.0,           # mm, 前方净距低于此值视为"贴脸"，先倒车再转向
    "back_speed": 200.0,         # mm/s, 倒车速度
    "back_max_time": 1.5,        # s, 最长倒车时间（防止持续倒车）
}
CONFIG_KEYS = set(DEFAULT_CFG.keys()) | {"avoid_enabled", "auto_drive"}


def load_cfg():
    cfg = dict(DEFAULT_CFG)
    try:
        with open(CFG_FILE) as f:
            saved = json.load(f)
        if isinstance(saved, dict):
            for k, v in saved.items():
                if k in DEFAULT_CFG:
                    cfg[k] = v
    except (OSError, ValueError):
        pass
    return cfg


def save_cfg(cfg):
    try:
        with open(CFG_FILE, "w") as f:
            json.dump({k: cfg[k] for k in DEFAULT_CFG}, f)
    except OSError:
        pass


BAUD_MAP = {
    9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
    57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400,
    460800: termios.B460800,
}


def open_serial(port, baud):
    if isinstance(baud, int) and baud in BAUD_MAP:
        baud = BAUD_MAP[baud]
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = 0; a[1] = 0; a[3] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[4] = baud; a[5] = baud
    a[6][termios.VMIN] = 0; a[6][termios.VTIME] = 1
    termios.tcsetattr(fd, termios.TCSANOW, a)
    # CH9102 RTS -> BOOT0 on C30D: keep LOW to stay in run mode
    mcr = struct.unpack("I", fcntl.ioctl(fd, TIOCMGET, struct.pack("I", 0)))[0]
    mcr &= ~(TIOCM_DTR | TIOCM_RTS)
    fcntl.ioctl(fd, TIOCMSET, struct.pack("I", mcr))
    return fd


# ---------------- C30D ----------------
def c30d_frame(vx, vy, wz):
    d = bytes([0x7B, 0x00, 0x00]) + struct.pack(">hhh", int(vx), int(vy), int(wz))
    x = 0
    for b in d:
        x ^= b
    return d + bytes([x, 0x7D])


def s16(b, i):
    v = (b[i] << 8) | b[i + 1]
    return v - 65536 if v > 32767 else v


def u16(b, i):
    return (b[i] << 8) | b[i + 1]


def parse_c30d_telemetry(f):
    """24-byte frame -> dict (XOR check done by caller)."""
    return {
        "flag_stop": f[1],
        "voltage": round(u16(f, 20) / 1000.0, 2),
        "vx": s16(f, 2), "vy": s16(f, 4), "wz": s16(f, 6),
    }


# ---------------- LD14P ----------------
LD14P_FRAME = 47
CRC8_TABLE = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = ((_c << 1) ^ 0x4D) & 0xFF if _c & 0x80 else (_c << 1) & 0xFF
    CRC8_TABLE.append(_c)


def crc8(data):
    c = 0
    for b in data:
        c = CRC8_TABLE[c ^ b]
    return c


def u16le(b, i):
    return b[i] | (b[i + 1] << 8)


def parse_ld14p_frame(f):
    """47-byte frame -> (speed, [(angle_deg_int, dist_mm), ...]) or None if bad."""
    if crc8(f[:-1]) != f[-1]:
        return None
    speed = u16le(f, 2)
    start = u16le(f, 4)
    end = u16le(f, 42)
    span = (end - start) % 36000  # 0.01 deg
    pts = []
    for k in range(12):
        dist = u16le(f, 6 + k * 3)
        ang = int((start + span * k / 11.0) / 100.0) % 360
        pts.append((ang, dist))
    return speed, pts


def split_frames(buf, header, tail_at, length):
    """Yield valid frames and return remaining buffer."""
    frames = []
    i = 0
    while i <= len(buf) - length:
        if buf[i] == header[0] and (len(header) == 1 or buf[i + 1] == header[1]):
            f = buf[i:i + length]
            if tail_at is not None:
                x = 0
                for k in range(tail_at):
                    x ^= f[k]
                if x != f[tail_at]:
                    i += 1
                    continue
            frames.append(f)
            i += length
        else:
            i += 1
    return frames, buf[max(0, i - length + 1):]
