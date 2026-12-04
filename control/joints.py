"""The arm's joints, in the sim's terms, and the calibration that maps them to servo readings.

A calibrated servo reads 2048 when its joint is at the sim's 0 (arm straight up), and
`direction` says whether the reading rises (+1) or falls (-1) as the joint moves the sim's + way:

    reading   = 2048 + direction * angle_rad * 4096 / (2 pi)
    angle_rad = direction * (reading - 2048) * 2 pi / 4096

Joint ranges come from the sim model (sim/model/talos.xml), so the sim and the arm can't drift apart.
"""

import json
import math
import time
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from datetime import date
from pathlib import Path

from bus import LOCK, MAX_ANGLE, MIN_ANGLE, PRESENT_POSITION, TEMPERATURE, TORQUE, Bus, BusError  # noqa: F401

HERE = Path(__file__).resolve().parent
SIM_MODEL = HERE.parent / "sim" / "model" / "talos.xml"
CALIBRATION = HERE / "calibration.json"

# Sim joint names in order, with the servo IDs set in phase 2
NAMES = ["pan", "shoulder", "elbow", "wrist_flex", "wrist_roll", "gripper"]
IDS = {name: i + 1 for i, name in enumerate(NAMES)}

# Which way is + for each joint, as the sim defines it (sim/README.md, Driving)
PLUS = {
    "pan": "turn the arm counterclockwise, seen from above (towards the arm's left)",
    "shoulder": "tip the upper arm forward and down",
    "elbow": "bend the forearm down",
    "wrist_flex": "point the gripper down",
    "wrist_roll": "turn the gripper clockwise, looking along the arm from the base",
    "gripper": "open the jaw",
}
MINUS = {
    "pan": "turn the arm clockwise, seen from above (towards the arm's right)",
    "shoulder": "tip the upper arm back and up",
    "elbow": "straighten the forearm up",
    "wrist_flex": "point the gripper up",
    "wrist_roll": "turn the gripper counterclockwise, looking along the arm from the base",
    "gripper": "close the jaw",
}

CENTRE = 2048
COUNTS_PER_RAD = 4096 / (2 * math.pi)

# More registers (bus.py has the rest)
OFFSET = 31            # 2 bytes, EEPROM: position offset, sign in bit 11
ACCELERATION = 41      # 1 byte, RAM: 100 counts/s^2 each (8.8 deg/s^2), 0 = no limit
GOAL_POSITION = 42     # 2 bytes, RAM
GOAL_SPEED = 46        # 2 bytes, RAM: counts/s
TORQUE_LIMIT = 48      # 2 bytes, RAM: 0.1 % of max
PRESENT_LOAD = 60      # 2 bytes: 0.1 %, sign in bit 10
PRESENT_CURRENT = 69   # 2 bytes: 6.5 mA each


def sim_ranges():
    """{name: (low, high)} in radians, from the sim model."""
    root = ET.parse(SIM_MODEL).getroot()
    ranges = {}
    for j in root.iter("joint"):
        if j.get("name") in NAMES:
            lo, hi = map(float, j.get("range").split())
            ranges[j.get("name")] = (lo, hi)
    missing = set(NAMES) - set(ranges)
    if missing:
        raise SystemExit(f"{SIM_MODEL} has no range for {', '.join(sorted(missing))}.")
    return ranges


def to_ticks(rad, direction):
    return round(CENTRE + direction * rad * COUNTS_PER_RAD)


def to_rad(ticks, direction):
    return direction * (ticks - CENTRE) / COUNTS_PER_RAD


def encode_offset(value):
    """The offset register keeps the sign in bit 11: -5 is stored as 2048 + 5."""
    if not -2047 <= value <= 2047:
        raise ValueError(f"offset {value} is out of range")
    return value if value >= 0 else (-value) | 0x800


def decode_offset(raw):
    return -(raw & 0x7FF) if raw & 0x800 else raw & 0x7FF


def decode_load(raw):
    """Present load in % of max, signed."""
    mag = (raw & 0x3FF) / 10
    return -mag if raw & 0x400 else mag


def load_calibration(path=CALIBRATION):
    if not path.exists():
        raise SystemExit(f"No calibration yet ({path.name}). Run: control\\run.bat calibrate.py")
    return json.loads(path.read_text())


def save_calibration(cal, path=CALIBRATION):
    cal["date"] = date.today().isoformat()
    path.write_text(json.dumps(cal, indent=2) + "\n")


def wait_for_enter(render, every=0.1):
    """Print render() on one line, refreshed, until Enter. Returns False if q was typed."""
    try:
        import msvcrt
    except ImportError:      # not Windows: no live line, just wait
        print(render())
        return input("[Enter, or q to quit] ").strip().lower() != "q"
    print("[Enter, or q to quit]")
    while True:
        print("\r" + render() + "   ", end="", flush=True)
        t = time.time()
        while time.time() - t < every:
            if msvcrt.kbhit():
                key = msvcrt.getwch()
                if key in "\r\n":
                    print()
                    return True
                if key.lower() == "q":
                    print()
                    return False
            time.sleep(0.01)


class ArmBus(Bus):
    """Bus, plus the two-byte writes and EEPROM handling that calibration and motion need."""

    def write2(self, sid, reg, value):
        result, _ = self.packet.write2ByteTxRx(self.port, sid, reg, value)
        self._check(sid, f"write register {reg}", result)

    def position(self, sid):
        return self.read2(sid, PRESENT_POSITION)

    def positions(self, ids):
        return {sid: self.position(sid) for sid in ids}

    def torque(self, sid, on):
        self.write1(sid, TORQUE, 1 if on else 0)

    @contextmanager
    def eeprom(self, sid):
        """Unlock a servo's EEPROM for the writes inside the block, then lock it again."""
        self.write1(sid, LOCK, 0)
        try:
            yield
        finally:
            time.sleep(0.01)
            self.write1(sid, LOCK, 1)

    def require(self, ids):
        """Stop with advice unless every ID answers cleanly."""
        missing = [sid for sid in ids if self.ping(sid) != "ok"]
        if missing:
            raise BusError(f"IDs {', '.join(map(str, missing))} don't answer cleanly. Run scan.py; if the "
                           "servos still share ID 1, run set_ids.py first.")
