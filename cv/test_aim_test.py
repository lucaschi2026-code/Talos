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
import real_arm  # noqa: E402
from joints import GOAL_POSITION, NAMES, load_calibration, to_rad, to_ticks  # noqa: E402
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
        self.target, self.on = np.clip(self.q, self.low, self.high), True
        self.q = self.target + np.clip(self.q - self.target, -0.005, 0.005)     # RealArm.hold() eases it back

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
swing = np.radians([-68, 70, 0, 0, 0, 0])      # stretched out sideways
check("phone" in reach.touching(swing)[1], "it knows about the pole the phone stands on")
reach_up = np.radians([-51, 20, 20, 0, 0, 0])
high_up = reach.touching(reach_up)[1]
reach.place_phone((*CAMERA[:2], 470))
check(not high_up and "phone" in reach.touching(reach_up)[1], "and about the phone itself, if it hung low enough to hit")
reach.place_phone(CAMERA)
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

# 2026-12-25: it wouldn't grab this cube, because "the way there would touch the phone". It's nowhere near
real = Reach(*limits.T, thing="cube", box=CUBE_BOX)
resting, ways = np.radians([-79.1, -28.3, 98, 74.1, 0, 0]), 0
real.place_phone((148, -264, 557))
for at in ((126, -163), (127, -170), (183, -84), (218, -145)):
    real.place_thing(at, 1.52)
    for height in (HEIGHT, 60, 100):
        there = real.over(at, height, 1.52)
        real.route(resting, there)
        real.route(there, resting)
        ways += 1
check(ways == 12, "it goes to cubes on the right, under the phone, and back")

# Choosing where it rests: R, R, put it there by hand, R
import rest as rests  # noqa: E402
with tempfile.TemporaryDirectory() as tmp:
    kept, aside = Path(tmp) / "rest.json", np.radians([-70, -50, 92, 80, 5, 20.0])
    b = Bench(on=True)
    b.test.rest = rests.Rest(kept)
    b.test.choose_rest()
    check(b.driver.torque and "Hold the arm" in b.test.note, "R warns first, with the motors still on")
    b.test.rest.asked -= 2 * rests.SURE
    b.test.choose_rest()
    check(b.driver.torque, "an R long after the warning only warns again")
    b.test.choose_rest()
    check(not b.driver.torque and not kept.exists(), "R again and it's limp")
    b.arm.q = np.array([0, 60, 60, 60, 0, 0.0]) * np.pi / 180
    b.driver.step(b.t, DT)
    if b.test.reach.touching(b.driver.angles)[0] > 0.001:
        b.test.choose_rest()
        check(not kept.exists() and "Not saved" in b.test.note, f'a bad place is refused: "{b.test.note}"')
        b.test.choose_rest()
        b.test.choose_rest()
    else:
        check(False, "the bad place in this check is a bad place")
    b.arm.q = aside.copy()
    b.wait(0.2)
    b.test.choose_rest()
    check(b.driver.torque and np.allclose(rests.Rest(kept).pose, aside, atol=0.02), "put it there, R: it holds and it's saved")
    kept.unlink()
    b.test.choose_rest()
    b.test.choose_rest()
    b.test.motors()
    check(b.driver.torque and np.allclose(rests.Rest(kept).pose, aside, atol=0.02), "T instead of the last R saves it too")
    b.test.motors()
    kept.write_text(kept.read_text())
    before = kept.stat().st_mtime_ns
    b.test.motors()
    check(b.driver.torque and kept.stat().st_mtime_ns == before, "but T off and on by itself doesn't change it")
    b = Bench(on=True)
    b.test.rest = rests.Rest(kept)
    check("B = go to where it rests" in b.test.headline()[0], "opened again with the arm somewhere else, it offers to go there")
    b.test.go_back()
    check(b.wait(40, "looking") and np.allclose(b.arm.q[:JAW], aside[:JAW], atol=0.03), "and B does")
    check(b.hover(spot), "it goes to the cube from there")
    b.test.choose_rest()
    check(b.driver.torque and "Press B" in b.test.note, "R is refused over the cube")
    b.test.go_back()
    check(b.wait(40, "looking") and np.allclose(b.arm.q[:JAW], aside[:JAW], atol=0.03), "and comes back to rest there")
    b = Bench(on=True)
    b.test.rest = rests.Rest(kept)
    check(b.hover(spot), "started from somewhere else")
    b.test.go_back()
    check(b.wait(40, "looking") and np.allclose(b.arm.q[:JAW], aside[:JAW], atol=0.03), "it still ends up at rest")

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
folded[ELBOW] = np.radians(130)
b = Bench(folded)
b.test.motors()
check(not b.driver.torque and "zero is off" in b.test.note, f'motors stay off only for a reading that can\'t be true: "{b.test.note}"')
for rest in ((3.2, -38.1, 104.0, 102.3, -0.9, -0.4), (-78.0, -22.5, 105.4, 58.8, -1.0, -0.5), (20.5, -37.5, 105.4, 102.5, -0.9, -0.4)):
    b = Bench(np.radians(rest))
    ok = b.hover(cube((205, 10)))
    check(ok and b.driver.torque, f"resting with the elbow at {rest[2]:.0f} deg and the wrist at {rest[3]:.0f}: "
          f"T and G just work {b.test.note}")


class Servos:
    """RealArm's bus, with servos that turn at their set speed, on a clock that hold() waits on."""

    def __init__(self, arm, q):
        self.pos = {i: float(to_ticks(a, d)) for i, a, d in zip(arm.ids, q, arm.dirs)}
        self.goal, self.speed, self.on, self.fastest, self.t = {}, {i: real_arm.SPEED for i in arm.ids}, set(), 0, 0.0

    def position(self, sid):
        return round(self.pos[sid])

    def write2(self, sid, reg, value):
        (self.goal if reg == GOAL_POSITION else self.speed)[sid] = value

    def torque(self, sid, on):
        self.on.add(sid)

    def monotonic(self):
        return self.t

    def sleep(self, dt):
        self.t += dt
        for i in self.on:
            step = np.clip(self.goal[i] - self.pos[i], -self.speed[i] * dt, self.speed[i] * dt)
            self.fastest = max(self.fastest, abs(step) / dt)
            self.pos[i] += step


arm = real_arm.RealArm.__new__(real_arm.RealArm)
arm.j, arm.ids, arm.dirs = joints, [j["id"] for j in joints], [j["direction"] for j in joints]
arm.bus = real_arm.time = s = Servos(arm, np.radians((3.2, -38.1, 105.4, 102.3, -0.9, -0.4)))
before = dict(s.pos)
arm.hold()
inside = all(j["min"] - 12 <= s.pos[j["id"]] <= j["max"] + 12 for j in joints)
moved = {n for n, j in zip(NAMES, joints) if abs(s.pos[j["id"]] - before[j["id"]]) > 1}
check(inside and moved == {"elbow", "wrist_flex"} and s.fastest < real_arm.EASE + 0.1 and s.t < 1.5
      and set(s.speed.values()) == {real_arm.SPEED} and len(s.on) == 6,
      f"the real arm's code eases just the two folded joints back, at 10 deg/s, in {s.t:.1f} s, then sets the speed back")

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
