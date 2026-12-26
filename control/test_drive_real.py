"""Check that manual control keeps the fingers off the table, whatever keys are held. No hardware.

    control\\run.bat test_drive_real.py
"""

import sys
import tempfile
import time
from pathlib import Path

import mujoco
import numpy as np

import drive_real
from drive_real import CLEAR, JOINTS, PoseCheck, floor, step_targets
from joints import NAMES, SIM_MODEL, load_calibration, to_rad

fails, READY_CLEAR = 0, 30.0


def check(ok, what):
    global fails
    print(("  ok   " if ok else "  FAIL ") + what)
    fails += not ok


def raised(ready, check):
    """The sim's ready pose with the shoulder leaned back until it's well clear of the table: a place to start from."""
    ready = ready.copy()
    while check.above(ready) < READY_CLEAR:
        ready[1] -= np.radians(1)
    return ready


class Arm:
    low, high = np.array([sorted((to_rad(j["min"], j["direction"]), to_rad(j["max"], j["direction"])))
                          for j in (load_calibration()["joints"][n] for n in NAMES)]).T


m = mujoco.MjModel.from_xml_path(str(SIM_MODEL))
sim_ready = m.key("ready").qpos[:6].copy()
rng = np.random.default_rng(1)
tables = sys.modules["table"]
drive_real.measured = lambda: tables.measured("nowhere.json")
unmeasured, says = floor()
heights = [CLEAR + float(unmeasured((r, 0, 0))) for r in (150, 200, 250, 300, 350)]
check(says and heights[0] == heights[1] == 21 and np.all(np.diff(heights[1:]) > 9),
      "not measured: it stays " + ", ".join(f"{h:.0f}" for h in heights) + " mm up at 150, 200, 250, 300, 350 mm out")
with tempfile.TemporaryDirectory() as tmp:
    f = Path(tmp) / "table.json"
    for x, y in ((170, 90), (170, -90), (240, 60), (240, -60), (205, 0)):
        tables.add((x, y), 57, 57 - 5, f)
    drive_real.measured, drive_real.places = lambda: tables.measured(f), lambda: tables.places(f)
    known, says = floor()
near, far = (CLEAR + float(known((r, 0, 0))) for r in (220, 330))
check(not says and abs(near - 8) < 0.1 and far > 25,
      f"measured, 5 mm high: {near:.0f} mm up where it was measured, {far:.0f} mm up at 330 out")
for name, table in (("measured, 14 mm high and tilted", lambda p: 14 + 0.03 * (p[..., 0] - 200) - 0.03 * p[..., 1]),
                    ("not measured", unmeasured)):
    poses, least, blocked = PoseCheck(m, table), 99.0, 0
    ready = raised(sim_ready, poses)
    check(READY_CLEAR <= poses.above(ready) < READY_CLEAR + 6 and np.all(ready >= Arm.low) and poses.depth(ready) == 0,
          f"table {name}: the ready pose is {poses.above(ready):.0f} mm above it")
    for run in range(12):
        q = targets = ready.copy()
        for k in range(40):
            keys = {j: int(rng.choice([-1, 0, 1], p=[.2, .5, .3])) for j in JOINTS}
            for _ in range(6):
                targets, note = step_targets(targets, q, keys, False, ready, 0.05, Arm, poses)
                q = q + (targets - q) * 0.6
                least, blocked = min(least, poses.above(q)), blocked + ("table" in note)
    check(blocked > 50 and least > CLEAR - 1, f"  mashing keys gets the arm {least:.1f} mm from it at the "
                                              f"closest ({blocked} moves refused)")
    for _ in range(400):
        targets, _ = step_targets(targets, q, {}, True, ready, 0.05, Arm, poses)
        q = q + (targets - q) * 0.6
        least = min(least, poses.above(q))
    check(np.abs(q - ready).max() < 0.02 and least > CLEAR - 1, "  R gets back to it from there, without going lower")
    rest = np.clip(np.radians([-79.1, -28.3, 98, 74.1, 0, 0]), Arm.low, Arm.high)      # the user's, 2026-12-25
    for _ in range(400):
        targets, _ = step_targets(targets, q, {}, True, rest, 0.05, Arm, poses)
        q = q + (targets - q) * 0.6
        least = min(least, poses.above(q))
    check(np.abs(q - rest).max() < 0.02 and least > CLEAR - 1, "  and to a rest position picked by hand")
    q = targets = ready.copy()
    # From too low, it can still go up
    low = next(q for s in np.linspace(0, 1, 200)
               if poses.above(q := ready + s * np.array([0, 1.2, 0.3, 0, 0, 0])) < CLEAR - 2)
    q, targets = low.copy(), low.copy()
    for _ in range(100):
        targets, _ = step_targets(targets, q, {"shoulder": -1}, False, ready, 0.05, Arm, poses)
        q = targets
    check(poses.above(q) > CLEAR + 20, "  and from too low it can still be driven up")
# Stretched out with the gripper tilted up, the wrist hangs lowest, not the fingers
poses = PoseCheck(m, unmeasured)
q = targets = raised(sim_ready, poses)
for keys, n in (({"wrist_flex": -1}, 80), ({"elbow": -1}, 25), ({"shoulder": 1}, 200)):
    for _ in range(n):
        targets, _ = step_targets(targets, q, keys, False, sim_ready, 0.05, Arm, poses)
        q = q + (targets - q) * 0.6
p = poses.points(q)
at = p[(p[:, 2] - unmeasured(p)).argmin()]
left = (p[:, 2] - np.hypot(p[:, 0], p[:, 1]) * np.tan(np.radians(4))).min()     # the 14 mm at 200 out the ruler showed
check(poses.above(q) > CLEAR - 1 and left > 0, f"stretched out: lowest part {at[2]:.0f} mm up, {np.hypot(*at[:2]):.0f} mm out; "
                                               f"tipped 4 deg like before the ring, still {left:.0f} mm")
t = time.perf_counter()
for _ in range(100):
    poses.allowed(q, q, q)
t = (time.perf_counter() - t) * 10
check(t < 8, f"one check takes {t:.1f} ms")
print("All good." if not fails else f"{fails} failed")
sys.exit(bool(fails))
