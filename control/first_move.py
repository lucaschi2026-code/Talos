"""Phase 4: the arm's first powered moves. Weak, slow, one joint at a time.

You put the arm in the ready pose by hand. All six servos then hold where they are, at a low torque
limit, and each joint in turn moves a few degrees the sim's + way and back (the - way if + would
reach a limit). After each move you say whether it went the right way. Everything is logged to control/logs/.

    control\\run.bat first_move.py                     # every joint: gripper and wrist first, shoulder last
    control\\run.bat first_move.py --joint elbow       # just one
    control\\run.bat first_move.py --deg 5 --torque 30 # smaller moves; every joint's torque limit 30 %

Stopping: Ctrl+C at any time makes every joint hold where it is (torque stays on, so the arm
doesn't drop). Then support the arm and press Enter to let it go limp.
"""

import argparse
import csv
import math
import sys
import time
from datetime import datetime

from bus import BusError
from joints import (ACCELERATION, GOAL_POSITION, GOAL_SPEED, HERE, IDS, MINUS, NAMES, PLUS, PRESENT_CURRENT, PRESENT_LOAD,
                    SIM_MODEL, TEMPERATURE, TORQUE_LIMIT, ArmBus, decode_load, load_calibration, to_rad,
                    wait_for_enter)

ORDER = ["gripper", "wrist_roll", "wrist_flex", "elbow", "pan", "shoulder"]  # cheapest mistakes first

# Torque limit, % of the servo's max. The sim says holding the ready pose takes about 19 % at the
# shoulder and 13 % at the elbow; arm straight out, 32 % and 17 %. These leave room for that.
TORQUE_PCT = {"pan": 30, "shoulder": 45, "elbow": 35, "wrist_flex": 30, "wrist_roll": 25, "gripper": 25}
ACCEL = 20          # x 100 counts/s^2: about 175 deg/s^2
SPEED = 500         # counts/s: about 44 deg/s, the sim's jog speed
ARRIVED = 10        # counts (0.9 deg) from the goal counts as there
TIMEOUT = 4.0       # s to reach a goal


class Arm:
    """The real arm, through calibration.json."""

    def __init__(self, bus, cal, log):
        self.bus, self.cal, self.log = bus, cal, log
        self.j = cal["joints"]
        self.t0 = time.time()

    def sid(self, name):
        return self.j[name]["id"]

    def position(self, name):
        return self.bus.position(self.sid(name))

    def sample(self, name, goal):
        sid = self.sid(name)
        pos = self.bus.position(sid)
        load = decode_load(self.bus.read2(sid, PRESENT_LOAD))
        current = self.bus.read2(sid, PRESENT_CURRENT) * 6.5
        temp = self.bus.read1(sid, TEMPERATURE)
        self.log.writerow([f"{time.time() - self.t0:.3f}", name, goal, pos,
                           f"{math.degrees(to_rad(pos, self.j[name]['direction'])):.2f}", load, f"{current:.0f}", temp])
        return pos, load, temp

    def hold_here(self):
        """Every joint's goal = where it is now. Safe to call any time."""
        for name in NAMES:
            sid = self.sid(name)
            self.bus.write2(sid, GOAL_POSITION, self.bus.position(sid))

    def power_up(self, torque_pct):
        for name in NAMES:
            sid = self.sid(name)
            self.bus.write2(sid, TORQUE_LIMIT, int(torque_pct[name] * 10))
            self.bus.write1(sid, ACCELERATION, ACCEL)
            self.bus.write2(sid, GOAL_SPEED, SPEED)
        self.hold_here()                       # before torque on, or a servo jumps to its old goal
        for name in NAMES:
            self.bus.torque(self.sid(name), True)

    def release(self):
        for name in NAMES:
            self.bus.torque(self.sid(name), False)

    def move(self, name, goal):
        """Go to `goal` counts, logging. Returns (reached, worst load %)."""
        goal = max(self.j[name]["min"], min(self.j[name]["max"], goal))
        self.bus.write2(self.sid(name), GOAL_POSITION, goal)
        t, worst = time.time(), 0.0
        while time.time() - t < TIMEOUT:
            pos, load, _ = self.sample(name, goal)
            worst = max(worst, abs(load))
            if abs(pos - goal) <= ARRIVED:
                time.sleep(0.2)
                return True, worst
            time.sleep(0.03)
        return False, worst


def sim_holding(angles):
    """The sim's holding torque at these angles, % of stall, per joint. None if MuJoCo won't load."""
    try:
        import mujoco
    except ImportError:
        return None
    m = mujoco.MjModel.from_xml_path(str(SIM_MODEL))
    d = mujoco.MjData(m)
    for n in NAMES:
        d.qpos[m.joint(n).qposadr[0]] = angles[n]
    mujoco.mj_forward(m, d)
    stall = m.actuator_forcerange[0, 1]
    return {n: 100 * abs(d.qfrc_bias[m.joint(n).dofadr[0]]) / stall for n in NAMES}


def yes(prompt):
    return input(prompt + " [y/n] ").strip().lower().startswith("y")


def run(arm, joints, deg, torque_pct):
    j = arm.j
    print("Put the arm in the ready pose by hand (elbow bent, gripper pointing down and forward, as in "
          "sim/renders/ready.png) and hold it. Angles now:")
    if not wait_for_enter(lambda: "  ".join(
            f"{n} {math.degrees(to_rad(arm.position(n), j[n]['direction'])):+6.1f}" for n in NAMES)):
        return
    arm.power_up(torque_pct)
    print("Torque is on: every joint holds where it is. Let go slowly.")
    time.sleep(1.5)

    angles = {n: to_rad(arm.position(n), j[n]["direction"]) for n in NAMES}
    sim = sim_holding(angles)
    print(f"\nHolding loads (% of max). The servo's load is its drive duty, close to % of stall when still.")
    print(f"  {'joint':<11} {'servo':>6} {'sim':>6} {'limit':>6}")
    for n in NAMES:
        _, load, temp = arm.sample(n, arm.position(n))
        print(f"  {n:<11} {load:+6.1f} {sim[n] if sim else float('nan'):6.1f} {torque_pct[n]:6.0f}   {temp} C")

    step = round(deg * 4096 / 360)
    for name in joints:
        start = arm.position(name)
        # Move the + way, unless that runs into the limit (the elbow starts near its own at ready).
        sign = 1
        goal = start + j[name]["direction"] * step
        if not j[name]["min"] <= goal <= j[name]["max"]:
            sign, goal = -1, start - j[name]["direction"] * step
        if not j[name]["min"] <= goal <= j[name]["max"]:
            print(f"\n{name}: no room for {deg} deg either way inside its limits. Skipped; try a smaller --deg.")
            continue
        way = PLUS[name] if sign > 0 else MINUS[name]
        print(f"\n{name}: will move {deg} deg the {'+' if sign > 0 else '-'} way ({way}) and back.")
        input("[Enter to move] ")
        ok, worst = arm.move(name, goal)
        print(f"  {'Got there' if ok else 'Did NOT get there'}: at {arm.position(name)} for goal {goal}, "
              f"worst load {worst:.0f} %.")
        if not ok:
            print(f"  If it's blocked, look for what it's touching. If it's straining, the {torque_pct[name]} % "
                  "torque limit may be too low for it: try --torque higher, a little at a time.")
        right_way = yes(f"  Did it {way}?")
        arm.move(name, start)
        if not right_way:
            print(f"  Then {name}'s direction is backwards. Stopping. Re-run calibrate.py and check the + way for "
                  f"{name} against the sim.")
            return
    print("\nAll done. Every joint moved the right way.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter (found automatically if left out)")
    ap.add_argument("--joint", choices=NAMES, help="test just this joint")
    ap.add_argument("--deg", type=float, default=10, help="how far each joint moves (default 10)")
    ap.add_argument("--torque", type=float, help="torque limit for every joint, %% of max (default per joint)")
    args = ap.parse_args()
    if not 0 < args.deg <= 30:
        sys.exit("--deg should be between 0 and 30 for first moves.")
    torque_pct = {n: args.torque for n in NAMES} if args.torque else TORQUE_PCT
    if any(not 5 <= p <= 100 for p in torque_pct.values()):
        sys.exit("--torque is a percentage, 5 to 100.")
    joints = [args.joint] if args.joint else ORDER

    cal = load_calibration()
    logs = HERE / "logs"
    logs.mkdir(exist_ok=True)
    log_path = logs / f"first_move_{datetime.now():%Y%m%d_%H%M%S}.csv"
    try:
        with ArmBus(args.port) as bus, open(log_path, "w", newline="") as f:
            log = csv.writer(f)
            log.writerow(["t_s", "joint", "goal", "position", "angle_deg", "load_pct", "current_mA", "temp_C"])
            bus.require(IDS.values())
            arm = Arm(bus, cal, log)
            try:
                run(arm, joints, args.deg, torque_pct)
            except KeyboardInterrupt:
                arm.hold_here()
                print("\nStopped: every joint is holding where it is.")
            finally:
                try:
                    input("\nSupport the arm, then press Enter to turn the torque off. ")
                except KeyboardInterrupt:
                    pass
                arm.release()
                print(f"Torque off. Log: {log_path.relative_to(HERE.parent)}")
    except BusError as e:
        sys.exit(f"ERROR: {e}\nIf torque was on, it still is: support the arm and unplug the 12 V supply.")


if __name__ == "__main__":
    main()
