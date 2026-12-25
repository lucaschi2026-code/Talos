"""Check the aim test with a pretend arm: the routes, the nudging, and everything that must stop it.

    control\\run.bat ..\\cv\\test_aim_test.py
"""

import json
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "control"))
from aim_test import HEIGHT, LAG, LOST, LOWEST, SPEED, Driver, Test, lines, picture_way  # noqa: E402
from bus import BusError  # noqa: E402
from find_blocks import Block  # noqa: E402
from find_markers import Table  # noqa: E402
from joints import NAMES, load_calibration, to_rad  # noqa: E402
from reach import CUBE_BOX, ELBOW, JAW, PAN, CantReach, Reach, wrap  # noqa: E402
from see_markers import fitting  # noqa: E402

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
        self.jammed, self.unplugged, self.written, self.sag = None, False, [], np.zeros(6)

    def _plug(self):
        if self.unplugged:
            raise BusError("no answer")

    def read(self):
        self._plug()
        if self.on:
            move = (self.target + self.sag - self.q) * 0.25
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


def cube(at=(198, 29), turn=20):
    return Block("cube", np.array(at, float), np.radians(turn), 0.95, np.zeros((4, 2)))


class Bench:
    def __init__(self, q=REST, on=False, out=None):
        self.arm, self.t = PretendArm(q, on), 0.0
        self.driver = Driver(self.arm)
        self.test = Test(self.driver, Reach(self.arm.low, self.arm.high, thing="cube", box=CUBE_BOX), out)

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
            seen = Block("cube", spot.centre + shake * (-1) ** k, spot.along, 0.95, spot.outline) if spot else None
            self.test.see(self.t, seen, CAMERA, good)

    def hover(self, spot):
        self.look(spot)
        if not self.driver.torque:
            self.test.motors()
        self.test.go()
        return self.wait(40, "hovering")


reach = Reach(*limits.T, thing="cube", box=CUBE_BOX)
reach.place_phone(CAMERA)

# Aiming, all over the area where the cube may lie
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
check(np.degrees(turned) < 3, f"the jaw closes square to the cube, within {np.degrees(turned):.1f} deg")
check(lean < 14, f"the gripper leans {lean:.0f} deg at most")
try:
    reach.over((330, 0), HEIGHT, 0)
    check(False, "too far away is refused")
except CantReach as e:
    check(True, f'too far away is refused: "{e}"')

# Obstacles
spot = cube()
reach.place_thing(spot.centre, spot.along)
above, down = (reach.over(spot.grip, h, spot.along) for h in (HEIGHT, 15))
check(reach.touching(above)[0] == 0, "hovering touches nothing")
check(reach.touching(down)[1] == {"cube"}, "lower down it knows it would touch the cube")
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
    check(not b.arm.written, "nothing moves until the cube has been seen")
    b.look(spot, shake=4)
    b.test.go()
    b.look(spot, good=False)
    b.test.go()
    check(not b.driver.route, "nor while it's moving about, or a marker is out of place")
    check(b.hover(spot), "then it goes, and says when it's there")
    tip = b.test.reach.tip(b.arm.q)[0]
    check(np.hypot(*(tip[:2] - spot.grip)) < 1 and abs(tip[2] - HEIGHT) < 1, "over the middle of the cube, 25 mm above it")
    steps = np.abs(np.diff(b.arm.written, axis=0)).max()
    check(steps <= SPEED * DT * 1.01, "no joint is ever told to go faster than 20 deg/s")
    low = min(b.test.reach.tip(q)[0][2] for q in b.arm.written)
    check(low > CUBE_BOX[2], f"the fingertips never went below {low:.0f} mm")
    b.look(cube((150, 60)))
    check(np.allclose(b.test.cube.grip, spot.grip), "the camera can't change its mind while the arm is over it")
    b.test.motors()
    check(b.driver.torque, "T is refused while it's over the cube")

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
    b.test.save()
    check(len(json.loads(out.read_text())["tries"]) == 1, "Enter twice over the same spot saves it once")
    for _ in range(20):
        b.test.nudge(up=-2)
        b.wait(0.3)
    check(LOWEST <= b.test.height <= LOWEST + 6 and b.test.reach.tip(b.arm.q)[0][2] > CUBE_BOX[2],
          f"it won't go lower than the cube: stops {b.test.height:.0f} mm up")
    for _ in range(60):
        b.test.nudge(move=(1.0, 0))
    check(np.hypot(*b.test.offset) <= 30, "nor be nudged more than 30 mm")
    b.wait(3)
    b.test.go_back()
    check(b.wait(40, "looking") and np.allclose(b.arm.q[:JAW], REST[:JAW], atol=0.02), "B takes it back to where it started")
    b.look(cube((190, -20), 80))
    b.test.go()
    check(b.wait(40, "hovering"), "and it can go again")
    b.test.save()
    b.wait(2)
    b.test.save()
    check(len(json.loads(out.read_text())["tries"]) == 2, "the second try is added to the first")

# A sagging arm, like the real one: the joints settle short of where they're told to go
with tempfile.TemporaryDirectory() as tmp:
    for at in ((198, 29), (175, 110), (195, -60)):
        out = Path(tmp) / "aim.json"
        b = Bench(out=out)
        b.arm.sag[[1, 2]] = np.radians([1.4, 0.8])
        spot = cube(at)
        b.hover(spot)
        first = b.test.reach.tip(b.arm.q)[0]
        b.wait(6)
        tip = b.test.reach.tip(b.arm.q)[0]
        b.test.save()
        kept = json.loads(out.read_text())["tries"][-1]
        check(HEIGHT - first[2] > 3 and np.abs(tip - (*at, HEIGHT)).max() < 1 and kept["nudged_mm"] == [0, 0],
              f"sagging {HEIGHT - first[2]:.0f} mm at {at}: it lifts itself back to within "
              f"{np.abs(tip - (*at, HEIGHT)).max():.1f} mm, with no nudge counted")
    b.arm.sag[[1, 2]] = np.radians([6, 4])
    n = len(b.arm.written)
    b.test.nudge(up=2)
    b.wait(10)
    check(b.test.steady and np.abs(b.test.sag).max() <= 12, "but it never adds more than 12 mm")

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
check("bent too far, by 5 deg" in b.test.note, "and it says which way and how far")
folded[ELBOW] = np.radians(-8)
b = Bench(folded)
b.test.motors()
check(not b.driver.torque and "too straight, by 6 deg" in b.test.note, "the other way round too")

limp = np.radians([-0.4, 6.0, 99.2, 70.8, -6.5, -4.8])      # how the real arm rested, limp, 2026-12-24
for spot in ((207, -127), (200, 20), (207, 110)):
    b = Bench(limp)
    b.test.hover, b.test.measure = 80, True
    ok = b.hover(cube(spot, 10))
    b.wait(6)
    lowest = min(reach.tip(q)[0][2] for q in b.arm.written) if b.arm.written else 0
    check(ok and abs(reach.tip(b.arm.q)[0][2] - 80) < 1.5, f"from limp and folded, it hovers at 80 mm over {spot} "
          f"(tip never under {lowest:.0f} mm) {b.test.note}")
    n = len(b.arm.written)
    b.test.nudge(up=-2.0)
    b.test.save()
    b.wait(1)
    check(len(b.arm.written) == n and "77 mm" in b.test.headline()[0], "it says to measure, and the other keys do nothing")

with tempfile.TemporaryDirectory() as tmp:       # --table: the ruler's number, typed in
    b, f = Bench(), Path(tmp) / "table.json"
    b.test.hover, b.test.measure, b.test.table = 60, True, f
    def typed(text):
        for c in text:
            b.test.type(c)
        shown = b.test.headline()[0]
        b.test.save()
        return shown
    typed("44")
    check(not f.exists() and b.hover(cube()), "nothing can be typed in before it hovers")
    b.wait(6)
    says = typed("449\b")
    kept = json.loads(f.read_text())["places"] if f.exists() else []
    check(says.endswith("44_") and len(kept) == 1 and kept[0]["ruler_mm"] == 44 and 10 < kept[0]["table_mm"] < 16,
          f"the ruler's number is kept: \"{b.test.note}\"")
    typed("4.4")
    check(len(json.loads(f.read_text())["places"]) == 1 and "can't be right" in b.test.note, f"cm by mistake: \"{b.test.note}\"")

b = Bench()
b.driver.start()
b.driver.running = False
b.driver.join(1)
check(not b.driver.is_alive(), "it closes cleanly")

# Text on the narrow window an upright phone gives
narrow, long = np.zeros((1000, 540, 3), np.uint8), [
    "Sees all 4, but marker 3 is 12 mm from where it should be", "cube: 159 mm forward, 187 mm right",
    "No picture from the phone: keep the page open", "Sees 2 of 4 markers. Missing: 0, 3"]
check(all(15 + cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, fitting(narrow, t, 15, 0.8), 5)[0][0] <= 540 for t in long),
      "no text runs off a narrow window")
messages = narrow.copy()
lines(messages, [("Arrows: put the fingertips over the middle of the cube. L = lower. Then Enter", (255, 255, 255)),
                 ("The shoulder is leaning too far forward, by 12 deg. Move it back by hand, then press T.", (255, 255, 255))])
check(messages[:, -6:].max() == 0, "nor do the wrapped messages")

# Arrow keys follow the picture: here the camera sees forward as right, and left as up
table = Table(np.array([[2.0, 0, 100], [0, -2.0, 500], [0, 0, 1]]), {}, 0)
check(np.allclose(picture_way(table, np.array([200, 30]), 1, 0), (1, 0))
      and np.allclose(picture_way(table, np.array([200, 30]), 0, -1), (0, 1)), "arrows match the picture")

print(f"\n{len(fails)} FAILED" if fails else "\nAll good.")
sys.exit(1 if fails else 0)
