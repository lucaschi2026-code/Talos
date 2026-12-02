"""Talk to Talos's servos through the Waveshare bus servo adapter.

The board turns USB into the Feetech servo bus. Each servo answers to its own ID. This module
opens the port and wraps Feetech's SDK (`pip install feetech-servo-sdk`, imported as
`scservo_sdk`) in a few calls that fail loudly instead of returning error codes.

Registers come from Waveshare's ST servo memory table (see NEXT_STEPS.md). Two-byte values are
low byte first, which is what `PacketHandler(0)` selects.
"""

import time

import scservo_sdk as scs
import serial
from serial.tools import list_ports

BAUD = 1_000_000            # factory setting of the STS3215
STS3215_MODEL = 777         # what an STS3215 reports as its model number

# The plan's IDs, matching SO-101
JOINTS = {1: "pan", 2: "shoulder", 3: "elbow", 4: "wrist flex", 5: "wrist roll", 6: "gripper"}

# Registers
MODEL = 3            # 2 bytes, read only
ID = 5               # EEPROM
MIN_ANGLE = 9        # 2 bytes, EEPROM
MAX_ANGLE = 11       # 2 bytes, EEPROM
TORQUE = 40          # RAM: 0 off, 1 on
LOCK = 55            # RAM: 0 = EEPROM writes stick, 1 = locked
PRESENT_POSITION = 56  # 2 bytes, counts 0-4095
VOLTAGE = 62         # 0.1 V
TEMPERATURE = 63     # deg C
STATUS = 65          # error bits

STATUS_BITS = {0: "voltage", 1: "angle sensor", 2: "overheat", 3: "overcurrent", 5: "overload"}

WCH_VID = 0x1A86     # the CH343 USB chip on the Waveshare adapter


class BusError(RuntimeError):
    pass


def find_port():
    """The adapter's COM port, if exactly one is plugged in."""
    ports = list(list_ports.comports())
    wch = [p for p in ports if p.vid == WCH_VID]
    if len(wch) == 1:
        return wch[0].device
    listing = "\n".join(f"  {p.device}: {p.description}" for p in ports) or "  (none)"
    if not wch:
        raise BusError("Couldn't find the bus servo adapter. Is it plugged in by USB? If no new COM "
                       "port shows up in Device Manager, install Waveshare's CH343 driver.\n"
                       f"Ports found:\n{listing}\nOr name the port with --port COM5.")
    raise BusError(f"More than one adapter-like port. Name it with --port.\nPorts found:\n{listing}")


def status_text(bits):
    names = [name for bit, name in STATUS_BITS.items() if bits & (1 << bit)]
    return ", ".join(names) if names else "ok"


class Bus:
    """One open servo bus. Use as `with Bus(port) as bus:`."""

    def __init__(self, port=None, baud=BAUD):
        self.port_name = port or find_port()
        self.port = scs.PortHandler(self.port_name)
        self.port.baudrate = baud
        self.packet = scs.PacketHandler(0)
        try:
            ok = self.port.openPort()
        except serial.SerialException as e:
            raise BusError(f"Couldn't open {self.port_name}: {e}. Check the port name in Device Manager, "
                           "and that no other program (another script, the sim) has it open.") from e
        if not ok:
            raise BusError(f"Couldn't open {self.port_name} at {baud} baud.")
        self.baud = baud

    def close(self):
        self.port.closePort()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ---------------------------------------------------------------- reading

    def ping(self, sid):
        """'ok', 'none' (nothing answered) or 'garbled' (a reply came back broken, which usually
        means two servos share this ID and answered at once)."""
        _, result, _ = self.packet.ping(self.port, sid)
        if result == scs.COMM_SUCCESS:
            return "ok"
        if result == scs.COMM_RX_TIMEOUT:
            return "none"
        return "garbled"

    def _check(self, sid, what, result):
        if result != scs.COMM_SUCCESS:
            raise BusError(f"ID {sid}, {what}: {self.packet.getTxRxResult(result)}")

    def read1(self, sid, reg):
        value, result, _ = self.packet.read1ByteTxRx(self.port, sid, reg)
        self._check(sid, f"read register {reg}", result)
        return value

    def read2(self, sid, reg):
        value, result, _ = self.packet.read2ByteTxRx(self.port, sid, reg)
        self._check(sid, f"read register {reg}", result)
        return value

    def info(self, sid):
        """Model, position, voltage (V), temperature (C) and status bits of one servo."""
        return dict(model=self.read2(sid, MODEL), position=self.read2(sid, PRESENT_POSITION),
                    voltage=self.read1(sid, VOLTAGE) / 10, temperature=self.read1(sid, TEMPERATURE),
                    status=self.read1(sid, STATUS))

    def scan(self, ids):
        """{id: 'ok' or 'garbled'} for every ID in `ids` that answered at all."""
        found = {}
        for sid in ids:
            state = self.ping(sid)
            if state != "none":
                found[sid] = state
        return found

    # ---------------------------------------------------------------- writing

    def write1(self, sid, reg, value):
        result, _ = self.packet.write1ByteTxRx(self.port, sid, reg, value)
        self._check(sid, f"write register {reg}", result)

    def change_id(self, old, new):
        """Give the servo at `old` the ID `new`, kept through power-off.

        Only one servo may answer at `old`, and nothing may answer at `new`."""
        if not 0 <= new <= 252:
            raise BusError(f"ID {new} is out of range (0-252).")
        if self.ping(new) != "none":
            raise BusError(f"Something already answers at ID {new}.")
        state = self.ping(old)
        if state != "ok":
            raise BusError(f"ID {old} " + ("doesn't answer." if state == "none" else
                                           "answers garbled: more than one servo has this ID."))
        self.write1(old, TORQUE, 0)
        self.write1(old, LOCK, 0)
        # The servo answers this write from its new ID, which the SDK would wait for under the old
        # one and report as a timeout. So send it without waiting, then check.
        result = self.packet.write1ByteTxOnly(self.port, old, ID, new)
        self._check(old, "write ID", result)
        time.sleep(0.05)
        self.port.ser.reset_input_buffer()
        if self.ping(new) != "ok":
            raise BusError(f"After the change, nothing answers at ID {new}. Run scan.py to see where it went.")
        self.write1(new, LOCK, 1)
        if self.read1(new, ID) != new:
            raise BusError(f"ID {new} answers, but its ID register doesn't read {new}.")
        leftover = self.ping(old)
        if leftover != "none":
            raise BusError(f"Changed one servo to {new}, but ID {old} still answers: there was more "
                           f"than one servo at {old}. Unplug all but one and try again.")
