"""Show where the real arm is. Only reads; never moves a servo or changes its torque.

    control\\run.bat watch.py           # one live line: each joint's angle, in the sim's degrees
    control\\run.bat watch.py --twin    # and the sim's viewer, posed like the real arm
    control\\run.bat watch.py --raw     # raw counts (works before calibration, e.g. to match IDs to joints)

With --twin, the live line also names any parts that touch the table or each other in that pose:
the sim found some poses inside the joint limits do.
"""

import argparse
import math
import sys
import time

from bus import BusError
from joints import IDS, NAMES, SIM_MODEL, TEMPERATURE, ArmBus, load_calibration, sim_ranges, to_rad, wait_for_enter

SHORT = {"pan": "pan", "shoulder": "sh", "elbow": "el", "wrist_flex": "flex", "wrist_roll": "roll", "gripper": "jaw"}


def read_angles(bus, cal):
    """{name: radians} in the sim's convention."""
    return {n: to_rad(bus.position(cal["joints"][n]["id"]), cal["joints"][n]["direction"]) for n in NAMES}


def line(angles, ranges):
    parts = []
    for n in NAMES:
        deg = math.degrees(angles[n])
        lo, hi = ranges[n]
        flag = "!" if not lo <= angles[n] <= hi else " "
        parts.append(f"{SHORT[n]} {deg:+6.1f}{flag}")
    return "  ".join(parts)


def contacts(m, d):
    """Pairs of bodies touching. The model has none in the zero or ready pose, so any is worth seeing."""
    def body(geom):
        name = m.body(m.geom_bodyid[geom]).name
        return "table" if name == "world" else name
    return sorted({tuple(sorted((body(c.geom1), body(c.geom2)))) for c in d.contact[:d.ncon]})


def twin(bus, cal, ranges):
    import mujoco
    import mujoco.viewer
    m = mujoco.MjModel.from_xml_path(str(SIM_MODEL))
    d = mujoco.MjData(m)
    qadr = [m.joint(n).qposadr[0] for n in NAMES]
    print("Close the viewer window or press Ctrl+C to stop.")
    with mujoco.viewer.launch_passive(m, d) as v:
        last_print = 0
        while v.is_running():
            angles = read_angles(bus, cal)
            for n, a in zip(NAMES, qadr):
                d.qpos[a] = angles[n]
            mujoco.mj_forward(m, d)
            v.sync()
            if time.time() - last_print > 0.1:
                touching = contacts(m, d)
                note = ("  TOUCHING: " + ", ".join(f"{a}-{b}" for a, b in touching)) if touching else ""
                print("\r" + line(angles, ranges) + note + " " * 20, end="", flush=True)
                last_print = time.time()
            time.sleep(0.02)
    print()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter (found automatically if left out)")
    ap.add_argument("--twin", action="store_true", help="also pose the sim's viewer like the real arm")
    ap.add_argument("--raw", action="store_true", help="show raw counts and temperatures instead of angles")
    args = ap.parse_args()
    try:
        with ArmBus(args.port) as bus:
            bus.require(IDS.values())
            if args.raw:
                print("Raw counts (2048 = centre after calibration), and temperature. Turn a joint by hand to "
                      "see which ID it is.")
                wait_for_enter(lambda: "  ".join(
                    f"{sid}:{n} {bus.position(sid):4d} {bus.read1(sid, TEMPERATURE)}C" for n, sid in IDS.items()))
                return
            cal, ranges = load_calibration(), sim_ranges()
            print("Degrees, as in the sim; ! means outside the sim's range.")
            if args.twin:
                twin(bus, cal, ranges)
            else:
                wait_for_enter(lambda: line(read_angles(bus, cal), ranges))
    except KeyboardInterrupt:
        print()
    except BusError as e:
        sys.exit(f"ERROR: {e}")


if __name__ == "__main__":
    main()
