"""Phase 2: give every servo its own ID, one at a time.

New STS3215s all answer as ID 1, and two servos at the same ID garble each other's replies. So the
servos are added to the chain one at a time, and each new one gets its ID before the next goes in:
pan 1, shoulder 2, elbow 3, wrist flex 4, wrist roll 5, gripper 6.

The pan servo's final ID is 1, the ID every new servo arrives with, so it sits at 10 until the
others are done.

    python control/set_ids.py                    # guided: walks through all six
    python control/set_ids.py --change 1 3       # one change, with only that servo at ID 1
    python control/set_ids.py --port COM5 ...    # name the port if it isn't found by itself

IDs are kept in EEPROM, so they survive power-off. Run scan.py after a power cycle to check.
Setting an ID turns that servo's torque off, so support the arm by hand while doing this.
"""

import argparse
import sys

from bus import JOINTS, Bus, BusError

PAN_TEMP = 10            # where the pan servo waits while the others arrive at ID 1
LOOK = range(0, 21)      # IDs to look at in each step (a full scan is scan.py's job)


class Quit(Exception):
    pass


def ask(prompt, read=input):
    reply = read(prompt + " [Enter, or q to quit] ").strip().lower()
    if reply == "q":
        raise Quit


def find_new(bus, assigned):
    """The one servo on the bus that isn't one of `assigned` {final id: current id}. Raises with
    advice if there's none, more than one, a collision, or an earlier servo has gone missing."""
    present = bus.scan(LOOK)
    garbled = sorted(i for i, s in present.items() if s == "garbled")
    if garbled:
        raise BusError(f"Replies collide at ID {', '.join(map(str, garbled))}. Either more than one new servo "
                       "is plugged in, or the new one has the same ID as one already set. Unplug the new one, "
                       "then plug in just one.")
    gone = [JOINTS[j] for j, cur in assigned.items() if cur not in present]
    if gone:
        raise BusError(f"Already-set servo(s) stopped answering: {', '.join(gone)}. Check the chain's plugs.")
    new = sorted(set(present) - set(assigned.values()))
    if not new:
        raise BusError(f"No new servo answered at IDs {LOOK.start}-{LOOK.stop - 1}. Check it's plugged in. "
                       "If it was given a higher ID before, find it with scan.py.")
    if len(new) > 1:
        raise BusError(f"More than one new servo answers (IDs {', '.join(map(str, new))}). Plug in one at a time.")
    return new[0]


def guided(bus, read=input):
    print(__doc__.split("\n\n")[0] + "\n")
    print("Support the arm: each servo's torque is turned off as its ID is set.\n")
    assigned = {}  # final ID -> ID it has right now
    for target, name in JOINTS.items():
        if target == 1:
            prompt = ("Step 1: connect ONLY the pan servo. Unplug every cable in the chain after it (pan to "
                      "shoulder, shoulder to elbow, elbow to wrist flex, wrist flex to wrist roll, wrist roll "
                      "to jaw), at whichever end is easier to reach. The board to pan cable stays in.")
        else:
            prompt = (f"Step {target}: plug back in the cable that brings the bus to the {name} servo. Only "
                      "that one: the servos further along stay unplugged.")
        want = PAN_TEMP if target == 1 else target
        while True:
            ask(prompt, read)
            try:
                cur = find_new(bus, assigned)
                if cur == want:
                    print(f"  The {name} servo is already at ID {want}.")
                else:
                    bus.change_id(cur, want)
                    print(f"  The {name} servo: ID {cur} -> {want}.")
                break
            except BusError as e:
                print(f"  Problem: {e}")
                prompt = "  Fix that, then look again."
        assigned[target] = want

    print(f"\nLast step: the pan servo from {PAN_TEMP} to its final ID 1.")
    bus.change_id(PAN_TEMP, 1)
    assigned[1] = 1

    present = bus.scan(LOOK)
    if present == {i: "ok" for i in JOINTS}:
        print("\nDone: exactly IDs 1-6 answer.")
        print("Power-cycle the arm (unplug the 12 V, wait 5 s, plug it back in), then run scan.py to check "
              "the IDs stuck. Then turn each joint by hand and check its position reading changes.")
        return True
    print(f"\nExpected exactly IDs 1-6, but these answer: {present}. Run scan.py.")
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter, e.g. COM5 (found automatically if left out)")
    ap.add_argument("--change", nargs=2, type=int, metavar=("OLD", "NEW"),
                    help="change one servo's ID; only one servo may be at OLD")
    args = ap.parse_args()
    try:
        with Bus(args.port) as bus:
            if args.change:
                old, new = args.change
                bus.change_id(old, new)
                print(f"ID {old} -> {new}. Power-cycle and run scan.py to check it stuck.")
            elif not guided(bus):
                sys.exit(1)
    except Quit:
        sys.exit("Stopped. IDs set so far are kept; run scan.py to see where things are.")
    except BusError as e:
        sys.exit(f"ERROR: {e}")


if __name__ == "__main__":
    main()
