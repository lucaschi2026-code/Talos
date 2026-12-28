"""Run sort_blocks.py on the simulated arm, with blocks and a box on the table. No phone, arm or window.

    control\\run.bat ..\\cv\\test_sort_blocks.py            # or only some: all colours real bar cylinder cubes lying standing far far2 far3 far4 far5 guessed touching misses stops box lid lid2 screen
"""

import json
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "control"))
import test_pick  # noqa: E402
from aim_test import Driver  # noqa: E402
from find_blocks import HEIGHT, SHAPES, TALL, Block  # noqa: E402
from find_object import lifted  # noqa: E402
from pick import CUBE_BOX, SPOTS, Aim  # noqa: E402
from reach import JAW, Reach  # noqa: E402
from sort_blocks import LEAN, Sort, draw_all  # noqa: E402
from test_pick import CAMERA, DT, HOME, SimArm, check, fails, wrong  # noqa: E402
from tray import NotABox, Tray  # noqa: E402

BOX_AT, BOX_TURN, INSIDE_BOX = np.array([70.0, 165.0]), 1.2, np.array([62.5, 53.5])
GRIP = dict(cube=0.3, bar=0.3, cylinder=0.35)     # friction. The jaw closes at an angle, and a cylinder has no flat side: at 0.3
                                                # it slowly slides out
SIX = [("green", "cube", (195, 5), 0.3), ("green", "bar", (170, -60), 0.9), ("green", "cylinder", (215, -50), 0),
       ("orange", "cube", (150, 40), 1.0), ("orange", "bar", (225, 60), 2.2), ("orange", "cylinder", (180, -115), 0)]


def turned(points, turn, at):
    c, s = np.cos(turn), np.sin(turn)
    return np.atleast_2d(points) @ np.array([[c, s], [-s, c]]) + at


class Bench:
    """The simulated arm with these blocks. The first one is test_pick's own cube, moved out of the way."""

    def __init__(self, blocks, box=BOX_AT, turn=BOX_TURN, know=True, sees=wrong, table=lambda xy: 0.0, grip=None, lid=None,
                 knows_lid=True, **arm):
        self.names, self.sees, self.box = [(c, k) for c, k, *_ in blocks], sees, (box, turn)

        def more(spec):
            for i, (_, kind, at, along) in enumerate(blocks):
                body = spec.worldbody.add_body(name=f"b{i}", pos=[at[0] / 1000, at[1] / 1000, 0.0126],
                                               quat=[np.cos(along / 2), 0, 0, np.sin(along / 2)])
                body.pos[2] = TALL.get(kind, HEIGHT) / 2000 + 0.0001
                body.add_freejoint()
                kinds = mujoco.mjtGeom
                shape = dict(type=kinds.mjGEOM_CYLINDER, size=[0.0125, 0.0125, 0]) if "cylinder" in kind else \
                    dict(type=kinds.mjGEOM_BOX, size=[0.025 if kind == "bar" else 0.0125, 0.0125, TALL.get(kind, HEIGHT) / 2000])
                if kind == "lying cylinder":        # its axis along the body's x
                    shape["quat"] = [np.sqrt(0.5), 0, np.sqrt(0.5), 0]
                body.add_geom(**shape, mass=0.02 if "bar" in kind else 0.01, contype=34, conaffinity=37, condim=4,
                              friction=[grip or GRIP[kind.split()[-1]], 0.005, 0.0001], priority=1, solref=[0.003, 1],
                              solimp=[0.98, 0.999, 0.0005, 0.5, 2])
            tray = spec.worldbody.add_body(name="tray", pos=[*box / 1000, 0], quat=[np.cos(turn / 2), 0, 0, np.sin(turn / 2)])
            a, b = INSIDE_BOX / 1000
            for x, y, u, v in ((a + .0015, 0, .0015, b + .003), (-a - .0015, 0, .0015, b + .003),
                               (0, b + .0015, a, .0015), (0, -b - .0015, a, .0015)):
                tray.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[x, y, 0.024], size=[u, v, 0.024], contype=34, conaffinity=47)

            if lid:
                real = Tray(turned(INSIDE_BOX * np.array([(1, 1), (-1, 1), (-1, -1), (1, -1)]), turn, box))
                real.lid = lid
                (x, y, z), (long, wide, _), (out, steep) = real.slab
                at, out = turned((x, y), real.along - turn, 0)[0], out + real.along - turn
                (co, so), (cs, ss) = ((np.cos(v / 2), np.sin(v / 2)) for v in (out, -steep))
                tray.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[*at / 1000, z / 1000], size=[long / 1000 - .01, wide / 1000 - .035, .0015],
                              quat=[co * cs, -so * ss, co * ss, so * cs], contype=34, conaffinity=47)

        self.arm, self.t, self.said = SimArm((500, 500), more=more, **arm), 0.0, []
        self.driver = Driver(self.arm)
        corners = turned(INSIDE_BOX * np.array([(1, 1), (-1, 1), (-1, -1), (1, -1)]), turn, box)
        self.tray = Tray([sees(c) for c in corners])
        self.tray.lid = lid if knows_lid else None
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / "box.json"
            self.tray.save(f)
            self.pick = Sort(self.driver, lambda tray: Reach(self.arm.low, self.arm.high, thing="cube", box=CUBE_BOX,
                                                             tray=tray and tray.solid, lean=LEAN, lid=tray and tray.slab), Aim(None), box=f,
                             table=table)
        self.pick.box = None
        if know:            # what the aim test and the 8 spots taught it
            self.pick.aim.tries = [dict(camera_mm=sees(np.array(s)).tolist(), arm_mm=list(s)) for s in SPOTS]
        self.start = [self.where(i) for i in range(len(blocks))]
        self.touched_box, self.hidden, self.asides = 0, set(), 0

    def where(self, i):
        p, R = self.arm.d.body(f"b{i}").xpos * 1000, self.arm.d.body(f"b{i}").xmat.reshape(3, 3)
        return p.copy(), np.arctan2(R[1, 0], R[0, 0])

    def boxed(self, i):
        off = turned(self.where(i)[0][:2] - self.box[0], -self.box[1], 0)[0]
        return bool((np.abs(off) < INSIDE_BOX).all()) and self.where(i)[0][2] < 48

    def moved(self, i):
        return float(np.hypot(*(self.where(i)[0] - self.start[i][0])[:2]))

    def seen(self):
        out = []
        for i, (colour, kind) in enumerate(self.names):
            p, along = self.where(i)
            if not self.boxed(i) and i not in self.hidden:
                same = SHAPES[kind][1]
                at = self.sees(p[:2])
                out.append(Block(kind, at, along % same if same else 0.0, 0.95, at + SHAPES[kind][0], colour))
        return out

    def in_view(self):
        """What the camera sees past the arm: the blocks, itself, and whether enough markers are in view."""
        q = self.driver.angles
        if np.abs(q - HOME)[:5].max() < 0.1:
            return self.seen(), CAMERA, True
        if self.pick.state == "working" and not self.pick.doing.startswith("Looking"):
            return [], CAMERA, False
        self.asides += self.pick.state == "working"
        hides = self.pick.lowest.hides
        markers = sum(not hides(q, CAMERA, [(x + a, y + b, 0) for a in (-25, 25) for b in (-25, 25)]) for x, y in self.pick.markers)
        blocks = [b for b in self.seen() if not hides(q, CAMERA, [(*(b.centre + c), z) for z in (0, b.height)
                                                                 for c in ((-12, -12), (-12, 12), (12, 12), (12, -12))])]
        return blocks, CAMERA, markers >= 3

    def run(self, seconds, until=None):
        m, d = self.arm.m, self.arm.d
        tray, loose = m.body("tray").id, self.arm.loose
        for k in range(int(seconds / DT)):
            self.t += DT
            self.driver.step(self.t, DT)
            for c in d.contact[:d.ncon]:
                pair = {int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])}
                self.touched_box += tray in pair and not (pair - {tray}) <= loose
            if k % 5 == 0:
                self.pick.see_all(self.t, *self.in_view())
            self.pick.tick()
            if self.pick.note and (not self.said or self.said[-1] != self.pick.note):
                self.said.append(self.pick.note)
            if until and until(self.pick):
                return True
        return until is None

    def ready(self):
        return self.run(5, lambda p: p.blocks is not None and self.driver.settled())

    def done(self, seconds=120):
        self.run(seconds, lambda p: p.state != "working")
        self.run(0.5)

    def choose(self, i):
        self.pick.click(lifted(self.sees(self.where(i)[0][:2]), 12.5, CAMERA))


def all():
    """Everything on the table into the box, one after the other."""
    b = Bench(SIX)
    b.ready()
    b.pick.go()
    looks = []
    b.run(500, lambda p: looks.append(p.doing) or p.state != "working")
    b.run(0.5)
    check(sum(x.startswith("Going back") and not y.startswith("Going back") for x, y in zip(looks, looks[1:])) == 1,
          "it goes back to where it rests only once, at the end")
    got = [b.boxed(i) for i in range(6)]
    check(got == [True] * 6 and b.pick.state == "ready", f'all six are in the box, {b.t / 6:.0f} s each: "{b.pick.note}" {got}')
    check(b.touched_box == 0 and b.arm.hit == 0, f"the arm never touched the box or the table ({b.touched_box}, {b.arm.hit:.1f} N)")


def colours():
    """Only the orange ones."""
    b = Bench(SIX)
    b.ready()
    b.pick.go("orange")
    b.done(300)
    got = [b.boxed(i) for i in range(6)]
    check(got == [False] * 3 + [True] * 3, f'2: only the orange ones, "{b.pick.note}" {got}')
    check(max(b.moved(i) for i in range(3)) < 3 and b.touched_box == 0, "and the green ones weren't pushed")


def _one_each(kind, places, grip=None, **arm):
    ok, notes = 0, []
    for at, along in places:
        b = Bench([("green", kind, at, along)], grip=grip, **arm)
        b.ready()
        b.choose(0)
        b.pick.go(one=True)
        b.done()
        fine = b.boxed(0) and b.pick.state == "ready" and b.touched_box == 0 and b.arm.hit == 0
        ok += fine
        if not fine:
            notes.append((at, along, b.pick.note, b.touched_box, b.arm.hit))
    check(ok == len(places), f"{kind}: {ok} of {len(places)} places and turns {notes or ''}")


def real():
    """The box and the rest position as they are on the real table."""
    global HOME
    was, HOME = HOME, np.radians([-79.1, -28.3, 98, 74.1, 0, 0])
    test_pick.HOME = HOME
    six = [(c, k, (x, y), a) for (c, k, _, a), (x, y) in
           zip(SIX, ((195, 5), (165, 45), (215, 60), (150, -25), (225, -40), (175, 105)))]
    b = Bench(six, box=np.array([160.0, -150.0]), turn=0.0)
    b.ready()
    b.pick.go()
    b.done(500)
    got = [b.boxed(i) for i in range(6)]
    check(got == [True] * 6, f'the real table: "{b.pick.note}" {got}')
    check(b.touched_box == 0 and b.arm.hit == 0, f"nothing touched ({b.touched_box}, {b.arm.hit:.1f} N)")
    b = Bench(six[:2], box=np.array([179.0, 218.0]), turn=-0.21)
    b.ready()
    b.pick.go()
    b.done(200)
    check(b.boxed(0) and b.boxed(1) and b.touched_box == 0, f'the box as far out as the arm can go: "{b.pick.note}"')
    HOME = test_pick.HOME = was


def bar():
    _one_each("bar", (((195, 0), 0.0), ((180, -60), 0.8), ((230, 30), 1.57), ((150, -90), 2.4), ((235, -40), 2.9)))


def cylinder():
    _one_each("cylinder", (((195, 0), 0.0), ((160, -80), 0.0), ((235, 30), 0.0), ((150, 40), 0.0)))


def cubes():
    _one_each("cube", (((195, 0), 0.0), ((165, -80), 0.8), ((235, 30), 1.2), ((140, 30), 0.4)))


def lying():
    """A cylinder on its round side: by its flat ends, whichever way they face."""
    _one_each("lying cylinder", (((195, 0), 0.0), ((180, -60), 0.8), ((210, 40), 1.57), ((160, -80), 2.5)))


def standing():
    """A bar on its end: near its top."""
    _one_each("standing bar", (((195, 0), 0.0), ((165, -80), 0.8), ((250, 30), 0.4), ((150, 40), 1.2)))


# The usual arm here is twice as floppy as the real one, to be hard on it. This one hangs as much too low and jumps as much
# from step to step as in the recordings: 4 mm and 1 mm at 25 cm (2026-12-26). Far out the difference matters
# The camera's error stops growing where the real measurements end, as it did there: going by the other spots, the two real
# ones furthest out are 4 and 5 mm off


def seen_far(xy):
    known = np.clip(xy, (90, -130), (265, 165))
    return np.asarray(xy, float) + wrong(known) - known


AS_REAL = dict(soft=60.0, sticky=0.35, sees=seen_far, late=0.08)
FAR = (("cube", (300, 0), 0.0), ("cylinder", (290, -190), 0.0), ("bar", (290, 100), 0.4), ("cube", (295, 195), 0.9),
       ("cube", (270, 60), 0.1), ("cylinder", (300, 60), 0.0), ("lying cylinder", (300, -100), 1.3), ("bar", (290, -150), -0.6),
       ("standing bar", (300, 60), 0.3), ("lying cylinder", (280, 150), 0.5), ("cube", (130, 5), 0.2), ("cube", (240, -120), 0.7),
       ("cube", (290, -190), 0.5), ("standing bar", (290, 180), 0.5), ("lying cylinder", (272, 127), 3.0), ("lying cylinder", (298, 30), 2.58))


def far(cases=FAR[:3]):
    """The far edge and corners of the grid, where the arm is floppy. It gets 65 of 70 random ones there (2026-12-26), so
    one of these may go wrong. But it may never press on the table or the box."""
    went, notes = 0, []
    for kind, at, along in cases:
        b = Bench([("green", kind, at, along)], grip=0.35, **AS_REAL)
        b.ready()
        b.choose(0)
        b.pick.go(one=True)
        b.done()
        went += b.boxed(0)
        if not b.boxed(0):
            notes.append(f'{kind} at {at}: "{b.pick.note or b.pick.doing}"')
        check(b.touched_box == 0 and b.arm.hit < 1, f"{kind} at {at}: pressed on the table with {b.arm.hit:.1f} N, on the box {b.touched_box}")
    check(went >= len(cases) - 1, f"far out: {went} of {len(cases)} in the box {'; '.join(notes)}")


def far2():
    far(FAR[3:6])


def far3():
    far(FAR[6:9])


def far4():
    far(FAR[9:12])


def far5():
    far(FAR[12:])


def guessed():
    """Beyond where the table was measured it may be higher or lower than it thinks."""
    for off in (-7.0, 7.0):
        def table(xy):
            return off * max(0.0, float(np.hypot(*np.asarray(xy, float)[:2])) - 280) / 80 * -1
        table.out = 280.0
        b = Bench([("green", "cube", (330, 100), 0.3)], table=table, **AS_REAL)
        b.ready()
        b.pick.go()
        b.done(200)
        check(b.boxed(0) and b.arm.hit < 3, f"the table at 34 cm {abs(off * 0.8):.0f} mm {'higher' if off > 0 else 'lower'} than guessed: "
              f'"{b.pick.note}", pressed on it with {b.arm.hit:.1f} N')


def touching():
    """Blocks close together: it finds a side with room, or says there isn't any."""
    b = Bench([("green", "cube", (190, 0), 0.0), ("orange", "cube", (190, -31), 0.0)])
    b.ready()
    b.choose(0)
    b.pick.go(one=True)
    b.done()
    check(b.boxed(0) and b.moved(1) < 4, f'6 mm apart: "{b.pick.note}", and the other one moved {b.moved(1):.1f} mm')
    ring = [("orange", "cube", (190 + x, y), 0.0) for x, y in ((31, 0), (-31, 0), (0, 31), (0, -31))]
    b = Bench([("green", "cube", (190, 0), 0.0), *ring])
    b.ready()
    before = b.driver.goal.copy()
    b.choose(0)
    b.pick.go(one=True)
    b.done()
    check("no room for the fingers" in b.pick.note and np.allclose(b.driver.goal, before) and not b.boxed(0),
          f'hemmed in: "{b.pick.note}", and it didn\'t move')
    check(b.pick.state == "ready", "and there's nothing to go back from")
    b.pick.go()
    b.done(400)
    got = [b.boxed(i) for i in range(5)]
    check(got == [True] * 5, f'A takes the outer ones first, then that one: "{b.pick.note}" {got}')


def misses():
    """The camera wrong by more than the jaw can make up for, and a block out of reach."""
    b = Bench([("green", "cube", (195, 0), 0.2)], sees=lambda xy: wrong(xy) + (0, 45), know=False)
    b.ready()
    b.pick.go()
    b.done(200)
    check(b.pick.state == "stopped" and "Missed" in b.pick.note, f'45 mm off, twice: "{b.pick.note}"')
    b = Bench([("green", "cube", (100, 0), 0.2), ("orange", "cube", (180, 20), 0)])
    b.ready()
    b.choose(0)
    check("too close" in b.pick.note, f'"{b.pick.note}"')
    b.pick.go()
    b.done(200)
    check(b.boxed(1) and "Left the green cube" in b.pick.note, f'A leaves that one: "{b.pick.note}"')
    b = Bench([("green", "cube", (195, 0), 0.2)])
    b.ready()
    b.pick.go()
    b.run(60, lambda p: p.doing.startswith("Carrying"))
    j = b.arm.m.jnt_qposadr[b.arm.m.body("b0").jntadr[0]]
    b.arm.d.qpos[j:j + 3] = 0.19, -0.05, 0.0126
    b.done(200)
    check(b.boxed(0) and any("1 in the box" in s for s in b.said), f'dropped on the way: it looks again and gets it: "{b.pick.note}"')
    check(b.asides > 0, "and it only moved aside to look, not back to where it rests")


def stops():
    b = Bench(SIX[:2])
    b.pick.go()
    check(b.pick.state == "ready" and "steadily" in b.pick.note, f'not before the camera sees them: "{b.pick.note}"')
    b.ready()
    b.pick.go(one=True)
    check(b.pick.state == "ready" and "Click" in b.pick.note, "G without a choice does nothing")
    b.pick.click((100, -200))
    check(b.pick.chosen is None and "No block" in b.pick.note, "a click beside them chooses nothing")
    before = b.driver.goal.copy()
    b.choose(1)
    b.run(1)
    check(b.pick.chosen and b.pick.chosen.name == "green bar" and np.allclose(before, b.driver.goal), f'"{b.pick.note}", and nothing moves')
    b.pick.go(one=True)
    check(b.run(60, lambda p: p.doing.startswith("Carrying")), "it grabs the one that was clicked")
    b.run(1.5)
    b.pick.stop()
    at = b.driver.angles.copy()
    b.run(2)
    check(b.pick.state == "stopped" and np.abs(b.driver.angles - at)[:JAW].max() < 0.03, "Space stops it where it is")
    b.pick.go()
    b.pick.new_box()
    check(b.pick.state == "stopped", "and it stays stopped")
    b.pick.go_back()
    b.done()
    check(np.hypot(*b.where(1)[0][:2]) > 100 and b.where(1)[0][2] < 60 and b.driver.angles[JAW] < np.radians(14), "B lets go of the block first")
    check(b.pick.state == "ready" and np.abs(b.driver.angles - HOME)[:5].max() < 0.05, "B takes it back")


def box():
    """Clicking the box, right and wrong."""
    b = Bench(SIX[:1])
    b.ready()
    true = turned(INSIDE_BOX * np.array([(1, 1), (-1, -1), (-1, 1), (1, -1)]), BOX_TURN, BOX_AT)     # not in order
    b.pick.new_box()
    for k, c in enumerate(true):
        check(b.pick.tray is None and f"{k} of 4" in b.pick.headline()[0], b.pick.headline()[0]) if k in (0, 3) else None
        b.pick.click(lifted(c, 48, CAMERA) + (2, -2))
    t = b.pick.tray
    check(t is not None and np.hypot(*(t.centre - BOX_AT)) < 4 and np.abs(t.size - (125, 107)).max() < 3, f'"{b.pick.note}"')
    b.pick.click(lifted(BOX_AT, 48, CAMERA))
    check("the box" in b.pick.note, f'a click in it: "{b.pick.note}"')
    for bad, what in ((true[[0, 1, 2, 2]], "a corner twice"), (true * 0.3 + BOX_AT, "much too small"),
                      (true + np.array([(0, 0), (0, 0), (60, 0), (0, 0)]), "one far off")):
        b.pick.new_box()
        for c in bad:
            b.pick.click(lifted(c, 48, CAMERA))
        check(b.pick.tray is None and "don't make a box" in b.pick.note, f'{what}: "{b.pick.note}"')
    for at, word in (((400, 100), "Can't get over"), ((70, 65), "too close")):
        b.pick.new_box()
        for c in true - BOX_AT + at:
            b.pick.click(lifted(c, 48, CAMERA))
        check(b.pick.tray is None and "Move the box" in b.pick.note and word in b.pick.note, f'box at {at}: "{b.pick.note}"')
    b.pick.rest.pose = b.pick.reach.over((32, -168), 30, np.arctan2(-168, 32))       # resting low
    b.pick.new_box()
    for c in true - BOX_AT + (32, -168):
        b.pick.click(lifted(c, 48, CAMERA))
    check(b.pick.tray is None and "where the arm rests" in b.pick.note, f'box under a low rest position: "{b.pick.note}"')
    with tempfile.TemporaryDirectory() as tmp:
        f = Path(tmp) / "box.json"
        t.save(f)
        again = Tray.load(f)
        check(np.allclose(again.corners, t.corners, atol=0.06) and again.height == 48 and Tray.load(Path(tmp) / "no") is None,
              "it's remembered for next time")
    b = Bench(SIX[:2])
    b.ready()
    b.pick.go()
    b.run(60, lambda p: p.doing.startswith("Carrying"))
    old = b.pick.tray
    b.pick.new_box()
    b.run(1)
    check(b.pick.state == "stopped" and b.pick.tray is None and "0 of 4" in b.pick.headline()[0], f'X while it works stops it: "{b.pick.note}"')
    b.pick.go_back()
    b.run(60, lambda p: p.state != "working")
    seen = [lifted(c, 48, CAMERA) for c in true]
    b.pick.click(seen[0])
    b.pick.click(seen[1] + 90)
    b.pick.undo()
    check(b.pick.state == "ready" and "1 of 4" in b.pick.headline()[0], "Backspace takes back one corner")
    b.pick.undo()
    check(b.pick.tray is None and "0 of 4" in b.pick.headline()[0], "and again the other")
    b.pick.undo()
    check(b.pick.tray is old, f'with none left it keeps the old box: "{b.pick.note}"')
    b.pick.new_box()
    for s in seen:
        b.pick.click(s)
    check(b.pick.tray not in (None, old), "and it can be chosen again after that")
    b.run(5, lambda p: p.blocks is not None and b.driver.settled())
    b.pick.go()
    b.done(150)
    check(b.boxed(0) and b.boxed(1) and b.touched_box == 0, f'then it carries on with the new one: "{b.pick.note}"')
    try:
        Tray.clicked(lifted(true, 48, CAMERA), CAMERA)
    except NotABox:
        check(False, "the right clicks make a box")


def lid():
    """Clicking the box's open lid."""
    b = Bench(SIX[:1])
    b.ready()
    t = b.pick.tray
    for k, far, high in ((0, 13, 162), (1, -11, 178), (2, 144, 34), (3, 60, 150)):
        middle, out, _ = t._side(k)
        b.pick.lid()
        check("lid" in b.pick.headline()[0], b.pick.headline()[0]) if k == 0 else None
        b.pick.click(lifted(middle + out * far, high, CAMERA) + (2, -2))
        got = b.pick.tray.lid
        check(got is not None and got[0] == k and abs(got[1] - far) < 12 and abs(got[2] - high) < 12 or "lid" in b.pick.note,
              f'side {k}, {far} mm out and {high} up: {got and [round(v) for v in got]}, "{b.pick.note}"')
        b.pick.tray.lid = None
    b.pick.lid()
    b.pick.click(lifted(t.centre, 48, CAMERA))
    check(t.lid is None and "doesn't look like" in b.pick.note, f'a click in the box: "{b.pick.note}"')
    middle, out, _ = t._side(0)
    t.click_lid(lifted(middle + out * 13, 162, CAMERA), CAMERA)
    with tempfile.TemporaryDirectory() as tmp:
        f = Path(tmp) / "box.json"
        t.save(f)
        check(np.allclose(Tray.load(f).lid, t.lid, atol=0.06), "it's remembered with the box")
        kept = json.loads(f.read_text())
        del kept["lid"]
        f.write_text(json.dumps(kept))
        check(Tray.load(f).lid is None, "a box.json from before still works")
    b.pick.lid()
    b.pick.lid()
    check(t.lid is None and b.pick.reach.m.body("box").geomnum[0] == 1, f'L twice: "{b.pick.note}"')
    b.pick.lid()
    b.pick.undo()
    check(not b.pick.lid_next and b.pick.tray is t, "Backspace: it doesn't want the lid after all")


def _with_lid(k):
    """A lid that stands up on the arm's side of the box: over it, or round it."""
    for know in (True, False):
        b = Bench(SIX[:2], box=np.array([174.0, 216.0]), turn=np.radians(-12), lid=(k, 13.0, 162.0), knows_lid=know)
        b.ready()
        b.pick.go()
        b.run(150, lambda p: p.state != "working")
        if know:
            check(b.boxed(0) and b.boxed(1) and b.touched_box == 0, f'lid on side {k}: both in, and it never touched it: "{b.pick.note}"')
        else:
            check(b.touched_box > 0, "without knowing about it, it does")


def lid2():
    """Working next to the lid."""
    _with_lid(2)


def screen():
    """What it looks like, from made-up pictures through the real finder. Saves a picture if given a folder."""
    import cv2
    from aim_test import lines
    from find_blocks import COLOURS, find_blocks
    from find_markers import Table
    from see_markers import WHITE
    from test_find_blocks_pictures import phone, picture_of
    P = phone(1440)
    table = Table(P[:, [0, 1, 3]], {}, 0)
    b = Bench(SIX, sees=lambda xy: np.asarray(xy, float))
    camera = CAMERA.astype(float)
    img = picture_of(P, [(k, at, np.degrees(a), c) for c, k, at, a in SIX])
    odd = []
    for k in range(15):
        b.pick.see_all(k * 0.1, find_blocks(img, table, COLOURS, b.pick.tray.hides(camera), odd), camera, True, odd)
    check(sorted(x.name for x in b.pick.blocks) == sorted(f"{c} {k}" for c, k, *_ in SIX) and not odd, "it finds all six in a picture")
    b.pick.click(lifted(np.array(SIX[4][2]), 12.5, camera))
    check(b.pick.chosen and b.pick.chosen.name == "orange bar", f'"{b.pick.note}"')
    shown = cv2.resize(img, None, fx=0.5, fy=0.5)
    draw_all(shown, b.pick, table, camera, 0.5)
    lines(shown, [b.pick.headline(), (b.pick.note, WHITE)])
    if len(sys.argv) > 2:
        cv2.imwrite(sys.argv[2], shown)


if __name__ == "__main__":
    parts = {f.__name__: f for f in (all, colours, real, bar, cylinder, cubes, lying, standing, far, far2, far3, far4, far5, guessed, touching, misses, stops, box, lid, lid2, screen)}
    for name in [a for a in sys.argv[1:] if a in parts] or parts:
        print(name)
        parts[name]()
    print(f"\n{len(fails)} FAILED" if fails else "\nAll good.")
    sys.exit(1 if fails else 0)
