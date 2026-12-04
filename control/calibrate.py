"""Phase 3: make each servo's reading mean the same angle as the sim.

With torque off, you move the arm by hand:
  1. into the zero pose (every joint at the sim's 0: arm straight up, gripper closed). Each servo's
     position offset is set so it reads 2048 there.
  2. one joint at a time, a little the sim's + way. That gives each joint's direction.
Then each joint's range from the sim, 2 degrees inside, goes into the servo's own angle limits, so
even a bug in our code can't drive a joint into a hard stop or a cable loop. Everything is saved
to control/calibration.json.

    control\\run.bat calibrate.py                # the whole calibration
    control\\run.bat calibrate.py --limits-only  # rewrite the servo limits from calibration.json
                                                #   (after the sim's joint ranges change)

The servos' torque is off the whole time: support the arm.
"""

import argparse
import math
import statistics
import sys
import time

from bus import BusError
from joints import (CENTRE, IDS, MAX_ANGLE, MIN_ANGLE, NAMES, OFFSET, PLUS, ArmBus, decode_offset,
                    encode_offset, load_calibration, save_calibration, sim_ranges, to_ticks, wait_for_enter)

MARGIN_DEG = 2          # servo limits sit this far inside the sim's range
JAW_SQUEEZE_DEG = 5     # the jaw's limit sits this far past closed
MIN_MOVE = 40           # counts (3.5 deg): a smaller move doesn't count as moving the joint
ZERO_TOLERANCE = 8      # counts: how close to 2048 a servo must read after its offset is set


class Quit(Exception):
    pass


def settle_position(bus, sid, n=5):
    return round(statistics.median(bus.position(sid) for _ in range(n)))


def set_offsets(bus):
    """Clear every offset, ask for the zero pose, then set each offset so the servo reads 2048."""
    for sid in IDS.values():
        with bus.eeprom(sid):
            bus.write2(sid, OFFSET, 0)

    print("\nStep 1 of 3: the zero pose.")
    print("  Move the arm straight up: pan facing forward, the upper arm, forearm and wrist in one vertical")
    print("  line, the gripper square to the arm, and the jaw closed. Compare with sim/renders/zero.png.")
    print("  Hold it there and press Enter. Raw readings (no offset yet):")
    ids = list(IDS.values())
    if not wait_for_enter(lambda: "  ".join(f"{n} {bus.position(IDS[n]):4d}" for n in NAMES)):
        raise Quit

    offsets, sign_seen = {}, set()
    for name in NAMES:
        sid = IDS[name]
        raw = settle_position(bus, sid)
        want = raw - CENTRE          # LeRobot's convention: reading = raw - offset
        if want > 2047:
            want -= 4096
        if want < -2047:
            want += 4096
        for candidate in (want, -want):
            with bus.eeprom(sid):
                bus.write2(sid, OFFSET, encode_offset(candidate))
            time.sleep(0.02)
            now = settle_position(bus, sid)
            if abs(now - CENTRE) <= ZERO_TOLERANCE:
                offsets[name] = candidate
                sign_seen.add(candidate == want or want == 0)
                break
        else:
            raise BusError(f"{name} (ID {sid}): couldn't make it read 2048 at the zero pose. It reads {now} "
                           f"with offset {candidate}. Was the joint held still? Run calibrate.py again.")
        stored = decode_offset(bus.read2(sid, OFFSET))
        print(f"  {name:<10} raw {raw:4d}  offset {stored:+5d}  now reads {now}")
    if len(sign_seen) > 1:
        print("  NOTE: the servos didn't all take the offset with the same sign. Tell the other agent.")
    return offsets


def find_directions(bus):
    print("\nStep 2 of 3: which way is + for each joint.")
    print("  For each joint: move ONLY that joint about 20-30 degrees the way described, hold it, press Enter.")
    print("  Not sure which way that is? Run sim\\run.bat drive.py and press that joint's + key.")
    directions = {}
    for name in NAMES:
        sid = IDS[name]
        while True:
            start = {n: settle_position(bus, IDS[n]) for n in NAMES}
            print(f"\n  {name}: {PLUS[name]}.")
            if not wait_for_enter(lambda: f"  {name} moved {bus.position(sid) - start[name]:+5d} counts"):
                raise Quit
            moved = {n: bus.position(IDS[n]) - start[n] for n in NAMES}
            biggest = max(moved, key=lambda n: abs(moved[n]))
            if abs(moved[name]) < MIN_MOVE:
                print(f"  It only moved {moved[name]:+d} counts ({abs(moved[name]) * 360 / 4096:.1f} deg). "
                      "Move it further and try again.")
                continue
            if biggest != name:
                print(f"  The {biggest} servo (ID {IDS[biggest]}) moved more than {name} did. Either another "
                      f"joint moved too, or the IDs are on the wrong servos. Check with scan.py / watch.py.")
                continue
            directions[name] = 1 if moved[name] > 0 else -1
            print(f"  {name}: + is {'up' if directions[name] > 0 else 'down'} in counts "
                  f"(direction {directions[name]:+d}). Move it back.")
            break
    return directions


def limits_for(name, direction, ranges, own=None):
    """Servo angle limits, in counts, for one joint. `own` is {"min": deg, "max": deg}, tighter limits
    the team chose on the real arm (calibration.json's "own_limits_deg")."""
    lo, hi = ranges[name]
    margin = MARGIN_DEG * 3.141592653589793 / 180
    # The jaw closes onto the fixed finger at 0. Let it go a little past, so it can squeeze shut: on
    # the real arm it closed 2 deg further than the zero pose's "closed". Its low torque limit keeps
    # that gentle.
    lo += -JAW_SQUEEZE_DEG * 3.141592653589793 / 180 if name == "gripper" else margin
    hi -= margin
    if own:
        lo = max(lo, math.radians(own.get("min", -1e9)))
        hi = min(hi, math.radians(own.get("max", 1e9)))
    a, b = to_ticks(lo, direction), to_ticks(hi, direction)
    return min(a, b), max(a, b)


def write_limits(bus, cal):
    ranges = sim_ranges()
    print("\nStep 3 of 3: the servos' own angle limits, from the sim's ranges.")
    for name in NAMES:
        j = cal["joints"][name]
        low, high = limits_for(name, j["direction"], ranges, cal.get("own_limits_deg", {}).get(name))
        if not 0 <= low < high <= 4095:
            raise BusError(f"{name}: limits {low}-{high} fall off the 0-4095 scale. Is the zero pose right?")
        with bus.eeprom(j["id"]):
            bus.write2(j["id"], MIN_ANGLE, low)
            bus.write2(j["id"], MAX_ANGLE, high)
        back = bus.read2(j["id"], MIN_ANGLE), bus.read2(j["id"], MAX_ANGLE)
        if back != (low, high):
            raise BusError(f"{name}: wrote limits {low}-{high} but they read back {back}.")
        j["min"], j["max"] = low, high
        print(f"  {name:<10} {low:4d} to {high:4d} counts")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter (found automatically if left out)")
    ap.add_argument("--limits-only", action="store_true", help="only rewrite the limits from calibration.json")
    args = ap.parse_args()
    try:
        with ArmBus(args.port) as bus:
            bus.require(IDS.values())
            if args.limits_only:
                cal = load_calibration()
                write_limits(bus, cal)
                save_calibration(cal)
                print("\nLimits rewritten and saved.")
                return
            print(__doc__.split("\n\n")[0])
            print("\nTurning torque off on all six servos. Support the arm.")
            input("[Enter when you're holding it] ")
            for sid in IDS.values():
                bus.torque(sid, False)
            offsets = set_offsets(bus)
            directions = find_directions(bus)
            cal = {"joints": {n: {"id": IDS[n], "offset": offsets[n], "direction": directions[n]} for n in NAMES},
                   "units": "counts; reading 2048 = the sim's 0; direction +1 means the reading rises as the "
                            "joint moves the sim's + way"}
            write_limits(bus, cal)
            save_calibration(cal)
            print("\nSaved control/calibration.json. Commit it.")
            print("Check: run  control\\run.bat watch.py --twin , move the arm by hand into the ready pose, "
                  "and the angles should read about pan 0, shoulder 20, elbow 95, wrist flex 35, roll 0, gripper 18.")
    except Quit:
        sys.exit("Stopped. Nothing was saved; the offsets written so far stay in the servos until the next run.")
    except BusError as e:
        sys.exit(f"ERROR: {e}")


if __name__ == "__main__":
    main()
