"""Phase 1: find every servo on the bus and report its health. Only reads; never writes to a servo.

Before running: 12 V supply on, both jumpers on the adapter set to B (USB), then USB plugged in.

    python control/scan.py               # finds the adapter's COM port by itself
    python control/scan.py --port COM5   # or name it
    python control/scan.py --ids 0-20    # quicker: only these IDs (the full 0-253 takes about 10 s)
"""

import argparse
import sys

from bus import BAUD, JOINTS, STS3215_MODEL, Bus, BusError, status_text

V_LOW, V_HIGH = 10.5, 13.0   # a 12 V supply should read about 12
T_WARM = 50                  # deg C: idle servos should be near room temperature


def parse_ids(text):
    lo, _, hi = text.partition("-")
    lo, hi = int(lo), int(hi or lo)
    if not 0 <= lo <= hi <= 253:
        raise argparse.ArgumentTypeError("IDs are 0-253, written like 0-253 or 5")
    return range(lo, hi + 1)


def report(bus, ids):
    """Scan, print a table and advice. Returns {id: info} for the servos that answered cleanly."""
    print(f"{bus.port_name} at {bus.baud:,} baud. Pinging IDs {ids.start}-{ids.stop - 1}...")
    found = bus.scan(ids)
    clean, garbled = {}, []
    for sid, state in found.items():
        if state == "garbled":
            garbled.append(sid)
            continue
        try:
            clean[sid] = bus.info(sid)
        except BusError as e:
            print(f"  ID {sid} answered a ping but not a read: {e}")
            garbled.append(sid)

    if clean:
        print(f"\n{'ID':>3}  {'joint':<11} {'model':>5}  {'position':>8}  {'voltage':>7}  {'temp':>5}  status")
        for sid, s in clean.items():
            print(f"{sid:>3}  {JOINTS.get(sid, '-'):<11} {s['model']:>5}  {s['position']:>8}  "
                  f"{s['voltage']:>5.1f} V  {s['temperature']:>3} C  {status_text(s['status'])}")

    warnings = []
    for sid in garbled:
        warnings.append(f"ID {sid} answered, but the reply came back broken. Usually two or more servos "
                        f"share ID {sid} and answered at once. Run set_ids.py.")
    for sid, s in clean.items():
        if s["model"] != STS3215_MODEL:
            warnings.append(f"ID {sid} reports model {s['model']}, not {STS3215_MODEL} (STS3215).")
        if not V_LOW <= s["voltage"] <= V_HIGH:
            warnings.append(f"ID {sid} sees {s['voltage']:.1f} V. Expected about 12 V: check the supply "
                            "is on and plugged into the adapter.")
        if s["temperature"] >= T_WARM:
            warnings.append(f"ID {sid} is at {s['temperature']} C.")
        if s["status"]:
            warnings.append(f"ID {sid} reports an error: {status_text(s['status'])}.")

    print()
    for w in warnings:
        print("WARNING: " + w)
    print(advice(clean, garbled))
    return clean


def advice(clean, garbled):
    ids = set(clean)
    if not ids and not garbled:
        return ("No servo answered. Check: 12 V on, both jumpers on B, the cable from the adapter to the pan "
                f"servo, and the baud rate (factory {BAUD:,}).")
    if ids == set(JOINTS) and not garbled:
        return "All six servos answer at IDs 1-6. Go on to phase 3 (calibration)."
    if ids <= {1} or 1 in garbled:
        return "The servos still share ID 1. Run: python control/set_ids.py"
    missing = sorted(set(JOINTS) - ids)
    extra = sorted(ids - set(JOINTS))
    parts = []
    if missing:
        parts.append("missing " + ", ".join(f"{m} ({JOINTS[m]})" for m in missing))
    if extra:
        parts.append("unexpected IDs " + ", ".join(map(str, extra)))
    return "Not the expected IDs 1-6: " + "; ".join(parts) + ". set_ids.py --change OLD NEW fixes one at a time."


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter, e.g. COM5 (found automatically if left out)")
    ap.add_argument("--ids", type=parse_ids, default=range(0, 254), help="IDs to ping, e.g. 0-20")
    ap.add_argument("--baud", type=int, default=BAUD)
    args = ap.parse_args()
    try:
        with Bus(args.port, args.baud) as bus:
            report(bus, args.ids)
    except BusError as e:
        sys.exit(f"ERROR: {e}")


if __name__ == "__main__":
    main()
