"""Check the aim test with a pretend arm: the routes, the nudging, and everything that must stop it.

    control\\run.bat ..\\cv\\test_aim_test.py
"""

import json
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "control"))
from aim_test import HEIGHT, LAG, LOST, LOWEST, SPEED, Driver, Test, picture_way  # noqa: E402
from bus import BusError  # noqa: E402
from find_markers import Table  # noqa: E402
from find_object import Found  # noqa: E402
from joints import NAMES, load_calibration, to_rad  # noqa: E402
from reach import CREEPER_BOX, ELBOW, JAW, PAN, CantReach, Reach, wrap  # noqa: E402

fails = []


def check(ok, what):
    print(("  ok   " if ok else "  FAIL ") + what)
    if not ok:
        fails.append(what)


joints = [load_calibration()["joints"][n] for n in NAMES]
limits = np.array([sorted((to_rad(j["min"], j["direction"]), to_rad(j["max"], j["direction"]))) for j in joints])
REST = np.radians([70, -55, 90, 88, 0, 10.0])        # folded up and turned aside
CAMERA = np.array([190, -233, 562.0])
DT = 0.02


class PretendArm:
    """Follows its goals with a little lag, like the servos. Can be jammed or unplugged."""

    def __init__(self, q=REST, on=False):
        self.q, self.target, self.on = np.array(q, float), np.array(q, float), on
        self.low, self.high = limits.T
        self.jammed, self.unplugged, self.written = None, False, []

    def _plug(self):
        if self.unplugged:
            raise BusError("no answer")

    def read(self):
        self._plug()
        if self.on:
            move = (self.target - self.q) * 0.25
            if self.jammed is not None:
                move[self.jammed] = 0
            self.q = self.q + move
        return self.q.copy(), np.zeros(6)

    def write(self, q):
        self._plug()
        self.target = np.clip(q, self.low, self.high)
        self.written.append(self.target.copy())
        return self.target

    def torque_is_on(self):
        return self.on

    def hold(self):
        self._plug()
        self.target, self.on = self.q.copy(), True

    def release(self):
        self._plug()
        self.on = False


def creeper(grip=(198, 29), head=-166):
    a = np.radians(head)
    centre = np.array(grip, float) + 9 * np.array([np.cos(a), np.sin(a)])
    return Found(centre, np.array(grip, float), a, 25.0, 20.0, 89.0, np.zeros((4, 2)))


class Bench:
    def __init__(self, q=REST, on=False, out=None):
        self.arm, self.t = PretendArm(q, on), 0.0
        self.driver = Driver(self.arm)
        self.test = Test(self.driver, Reach(self.arm.low, self.arm.high), out)

    def wait(self, seconds, until=None):
        for _ in range(int(seconds / DT)):
            self.t += DT
            self.driver.step(self.t, DT)
            self.test.tick()
            if until and self.test.state == until:
                return True
        return until is None

    def look(self, spot, times=12, good=True, shake=0.0):
        for k in range(times):
            self.t += 0.1
            grip = spot.grip + shake * (-1) ** k if spot else None
            self.test.see(self.t, Found(spot.centre, grip, spot.along, 25, 20, 89, spot.outline) if spot else None,
                          CAMERA, good)

    def hover(self, spot):
        self.look(spot)
        if not self.driver.torque:
            self.test.motors()
        self.test.go()
        return self.wait(40, "hovering")


reach = Reach(*limits.T)
reach.place_phone(CAMERA)

# Aiming, all over the area where the creeper may lie
worst, turned, lean, n = 0, 0, 0, 0
for x in range(140, 241, 20):
    for y in range(-80, 141, 20):
        if not 140 < np.hypot(x, y) < 250:
            continue
        for along in np.radians([-170, -100, -45, 0, 60, 120]):
            q = reach.over((x, y), HEIGHT, along)
            tip, opens, leaning = reach.tip(q)
            n += 1
            worst = max(worst, np.abs(tip - (x, y, HEIGHT)).max())
            turned = max(turned, abs(wrap(2 * (opens - along - np.pi / 2)) / 2))
            lean = max(lean, leaning)
            assert np.all(q >= reach.low - 1e-9) and np.all(q <= reach.high + 1e-9)
check(worst < 0.2, f"{n} places: fingertips where they should be, within {worst:.2f} mm")
check(np.degrees(turned) < 3, f"the jaw closes across the neck, within {np.degrees(turned):.1f} deg")
check(lean < 14, f"the gripper leans {lean:.0f} deg at most")
try:
    reach.over((330, 0), HEIGHT, 0)
    check(False, "too far away is refused")
except CantReach as e:
    check(True, f'too far away is refused: "{e}"')

# Obstacles
spot = creeper()
reach.place_creeper(spot.centre, spot.along)
above, down = (reach.over(spot.grip, h, spot.along) for h in (HEIGHT, 25))
check(reach.touching(above)[0] == 0, "hovering touches nothing")
check(reach.touching(down)[1] == {"creeper"}, "lower down it knows it would touch the creeper")
swing = above.copy()
swing[PAN] = np.radians(-75)
check("phone" in str(reach.blocked([above, swing])), "it knows about the phone and its stand")
clear = True
for start in (REST, np.radians([0, -50, 95, 90, 0, 40]), np.radians([-60, -30, 90, 60, 30, 0]), above):
    clear &= reach.blocked(reach.route(start, above)) is None
check(clear, "every route is clear, from four starting poses")

with tempfile.TemporaryDirectory() as tmp:
    out = Path(tmp) / "aim.json"
    b = Bench(out=out)
    b.test.go()
    b.wait(1)
    check(not b.arm.written, "nothing moves with the motors off")
    b.test.motors()
    b.test.go()
    b.wait(1)
    check(not b.arm.written, "nothing moves until the creeper has been seen")
    b.look(spot, shake=4)
    b.test.go()
    b.look(spot, good=False)
    b.test.go()
    check(not b.driver.route, "nor while it's moving about, or a marker is out of place")
    check(b.hover(spot), "then it goes, and says when it's there")
    tip = b.test.reach.tip(b.arm.q)[0]
    check(np.hypot(*(tip[:2] - spot.grip)) < 1 and abs(tip[2] - HEIGHT) < 1, "over the grip place, 60 mm up")
    steps = np.abs(np.diff(b.arm.written, axis=0)).max()
    check(steps <= SPEED * DT * 1.01, "no joint is ever told to go faster than 20 deg/s")
    low = min(b.test.reach.tip(q)[0][2] for q in b.arm.written)
    check(low > CREEPER_BOX[2], f"the fingertips never went below {low:.0f} mm")
    b.look(creeper((150, 60)))
    check(np.allclose(b.test.creeper.grip, spot.grip), "the camera can't change its mind while the arm is over it")
    b.test.motors()
    check(b.driver.torque, "T is refused while it's over the creeper")

    for _ in range(4):
        b.test.nudge(move=(1.0, 0))
    for _ in range(3):
        b.test.nudge(move=(0, -1.0))
    b.test.save()
    check(not out.exists(), "saving waits until the arm has settled")
    b.wait(2)
    tip = b.test.reach.tip(b.arm.q)[0]
    check(np.allclose(tip[:2], spot.grip + (4, -3), atol=0.5), "arrows move it 1 mm at a time")
    b.test.save()
    kept = json.loads(out.read_text())["tries"][-1]
    check(kept["nudged_mm"] == [4.0, -3.0] and kept["camera_mm"] == [198.0, 29.0], "Enter saves how far it was nudged")
    for _ in range(20):
        b.test.nudge(up=-2)
        b.wait(0.3)
    check(LOWEST <= b.test.height <= LOWEST + 4 and b.test.reach.tip(b.arm.q)[0][2] > CREEPER_BOX[2],
          f"it won't go lower than the creeper: stops {b.test.height:.0f} mm up")
    for _ in range(60):
        b.test.nudge(move=(1.0, 0))
    check(np.hypot(*b.test.offset) <= 30, "nor be nudged more than 30 mm")
    b.wait(3)
    b.test.go_back()
    check(b.wait(40, "looking") and np.allclose(b.arm.q[:JAW], REST[:JAW], atol=0.02), "B takes it back to where it started")
    b.look(creeper((170, -20), 80))
    b.test.go()
    check(b.wait(40, "hovering"), "and it can go again")
    b.test.save()
    check(len(json.loads(out.read_text())["tries"]) == 2, "the second try is added to the first")

b = Bench()
b.look(spot)
b.test.motors()
b.test.go()
b.wait(3)
b.test.stop()
at = b.arm.q.copy()
b.wait(2)
check(np.abs(b.arm.q - at).max() < np.radians(1.5) and b.test.state == "stopped", "Space stops it where it is")
b.test.go_back()
check(b.wait(40, "looking"), "and B still takes it back")

b = Bench()
b.look(spot)
b.test.motors()
b.arm.jammed = ELBOW
b.test.go()
b.wait(20)
check(b.test.state == "stopped" and "in the arm's way" in b.test.note, f'a stuck joint stops it: "{b.test.note}"')
check(np.abs(b.arm.target - b.arm.q)[:JAW].max() < LAG, "and it stops pushing")

b = Bench()
b.look(spot)
b.test.motors()
b.test.go()
b.wait(2)
b.arm.unplugged = True
b.wait(LOST * DT * 2)
check(b.test.state == "stopped", "losing the arm drops the move")
b.arm.unplugged = False
n = len(b.arm.written)
b.wait(2)
check(len(b.arm.written) == n, "and it doesn't carry on by itself afterwards")

folded = REST.copy()
folded[ELBOW] = np.radians(103)
b = Bench(folded)
b.test.motors()
check(not b.driver.torque, f'motors stay off when a joint is past its limit: "{b.test.note}"')

b = Bench()
b.driver.start()
b.driver.running = False
b.driver.join(1)
check(not b.driver.is_alive(), "it closes cleanly")

# Arrow keys follow the picture: here the camera sees forward as right, and left as up
table = Table(np.array([[2.0, 0, 100], [0, -2.0, 500], [0, 0, 1]]), {}, 0)
check(np.allclose(picture_way(table, np.array([200, 30]), 1, 0), (1, 0))
      and np.allclose(picture_way(table, np.array([200, 30]), 0, -1), (0, 1)), "arrows match the picture")

print(f"\n{len(fails)} FAILED" if fails else "\nAll good.")
sys.exit(1 if fails else 0)
