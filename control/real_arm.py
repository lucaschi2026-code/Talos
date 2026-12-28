"""The real arm in the sim's terms: six angles in radians, in the sim's joint order and directions.

One sync read gets every joint's position and load, and one sync write sends every target, so a
control loop can run at the sim's frame rate.
"""

import time

import numpy as np
import scservo_sdk as scs
from serial import SerialException

from bus import TORQUE, BusError
from joints import (ACCELERATION, GOAL_POSITION, GOAL_SPEED, NAMES, PRESENT_POSITION, TORQUE_LIMIT, ArmBus,
                    decode_load, load_calibration, to_rad, to_ticks)

# Torque limit while driving, % of the servo's max. Higher than first_move.py's, since driving
# reaches out and carries things: the calcs put the shoulder at about 60 % with 200 g at full reach.
# The gripper's is low on purpose: plenty for small blocks, and the fixed finger split once at 33.
TORQUE_PCT = {"pan": 40, "shoulder": 70, "elbow": 50, "wrist_flex": 40, "wrist_roll": 30, "gripper": 15}
ACCEL = 30     # x 100 counts/s^2
SPEED = 600    # counts/s, about 53 deg/s: a little over the jog speed, so it doesn't limit jogging
EASE = 115     # counts/s, about 10 deg/s: for a joint that rests past its limit when the motors come on
EASE_FOR = 4.0 # s: the longest to wait for that


class RealArm:
    speed = SPEED       # counts/s: the fastest any joint may go

    def __init__(self, port=None, cal=None):
        self.cal = cal or load_calibration()
        self.j = [self.cal["joints"][n] for n in NAMES]
        self.ids = [j["id"] for j in self.j]
        self.dirs = np.array([j["direction"] for j in self.j])
        # The servos' own limits, as angles
        a = np.array([[to_rad(j["min"], j["direction"]), to_rad(j["max"], j["direction"])] for j in self.j])
        self.low, self.high = a.min(axis=1), a.max(axis=1)
        self.bus = ArmBus(port)
        self.reader = scs.GroupSyncRead(self.bus.port, self.bus.packet, PRESENT_POSITION, 6)  # position, speed, load
        for sid in self.ids:
            self.reader.addParam(sid)
        self.writer = scs.GroupSyncWrite(self.bus.port, self.bus.packet, GOAL_POSITION, 2)
        self.bus.require(self.ids)

    def close(self):
        self.bus.close()

    def configure(self):
        for n, sid in zip(NAMES, self.ids):
            self.bus.write2(sid, TORQUE_LIMIT, int(TORQUE_PCT[n] * 10))
            self.bus.write1(sid, ACCELERATION, ACCEL)
            self.bus.write2(sid, GOAL_SPEED, self.speed)

    def read(self):
        """(angles in rad, loads in % of max, signed). A pulled USB cable comes out as a BusError."""
        try:
            return self._read()
        except SerialException as e:
            raise BusError(f"USB: {e}") from e

    def _read(self):
        """One sync read; falls back to one read per servo."""
        if self.reader.txRxPacket() == scs.COMM_SUCCESS and all(
                self.reader.isAvailable(sid, PRESENT_POSITION, 6) for sid in self.ids):
            pos = [self.reader.getData(sid, PRESENT_POSITION, 2) for sid in self.ids]
            load = [decode_load(self.reader.getData(sid, PRESENT_POSITION + 4, 2)) for sid in self.ids]
        else:
            self.bus.port.ser.reset_input_buffer()
            pos = [self.bus.position(sid) for sid in self.ids]
            load = [0.0] * 6
        return np.array([to_rad(p, d) for p, d in zip(pos, self.dirs)]), np.array(load)

    def write(self, angles):
        """Send every joint's target, kept inside the servos' limits."""
        angles = np.clip(angles, self.low, self.high)
        self.writer.clearParam()
        for sid, a, d in zip(self.ids, angles, self.dirs):
            t = to_ticks(a, d)
            self.writer.addParam(sid, [t & 0xFF, (t >> 8) & 0xFF])
        try:
            result = self.writer.txPacket()
        except SerialException as e:
            raise BusError(f"USB: {e}") from e
        if result != scs.COMM_SUCCESS:
            raise BusError(f"sync write: {self.bus.packet.getTxRxResult(result)}")
        return angles

    def torque_is_on(self):
        return all(self.bus.read1(sid, TORQUE) == 1 for sid in self.ids)

    def hold(self):
        """Hold where it is now: every goal = present position, then torque on. Safe any time.
        A limp arm can fold past a limit (the elbow rests at 105 deg, its limit is 98). Such a joint is
        brought back to its limit slowly, before this returns."""
        ease = {}
        for sid, j in zip(self.ids, self.j):
            now = self.bus.position(sid)
            goal = min(max(now, j["min"]), j["max"])
            if goal != now:
                ease[sid] = goal
                self.bus.write2(sid, GOAL_SPEED, EASE)
            self.bus.write2(sid, GOAL_POSITION, goal)
        try:
            for sid in self.ids:
                self.bus.torque(sid, True)
            end = time.monotonic() + EASE_FOR
            while any(abs(self.bus.position(sid) - goal) > 12 for sid, goal in ease.items()) and time.monotonic() < end:
                time.sleep(0.02)
        finally:
            for sid in ease:
                self.bus.write2(sid, GOAL_SPEED, self.speed)

    def release(self):
        for sid in self.ids:
            self.bus.torque(sid, False)
