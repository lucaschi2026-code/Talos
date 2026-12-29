"""Run push.py on the simulated arm with real physics, with made-up sightings of the block. No phone, arm or window.

    control\\run.bat ..\\rl\\test_push.py            # or only some: cube bar far refuse stop hidden gone shoved stuck same pictures window trained

Each part takes under a minute. All of them run at the same time, on 4 cores.
"""

import ast
import json
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "cv"), str(HERE.parent / "control")]
import push  # noqa: E402
import push_check  # noqa: E402
from find_blocks import SHAPES, Block  # noqa: E402
from pick import SHORT, Aim  # noqa: E402
from player import Player  # noqa: E402
from push import HALF, PLAYERS, THERE, Eye, Push, PushRecorder, draw_all  # noqa: E402
from push_check import GAME, LATE, REAL, Late, Rule  # noqa: E402
from reach import CUBE_BOX, Reach  # noqa: E402
from slide import SlideDriver  # noqa: E402
from test_pick import DT, HOME, SimArm  # noqa: E402
from touch_markers import Fingertip  # noqa: E402
from tray import Tray  # noqa: E402

CAMERA = np.asarray(GAME["CAMERA"], float)
fails = []


def check(ok, what):
    print(("  ok   " if ok else "  FAIL ") + what, flush=True)
    if not ok:
        fails.append(what)


def at(r, way):
    """mm, from mm and deg."""
    return r * np.array([np.cos(np.radians(way)), np.sin(np.radians(way))])


class Bench:
    """The arm, one block with real physics, others only the program knows of, and a phone. Places are as the camera sees them, mm."""
    shows = push_check.Table.shows

    def __init__(self, kind="cube", block=at(230, -30), turn=0.4, goal=at(230, 0), player=None, others=(), tray=None, table=0.0, slip=0.25, seed=0,
                 more=None):
        self.rng, self.kind, self.goal, self.long = np.random.default_rng(seed), kind, np.array(goal, float), 1 + (kind == "bar")
        self.camera, self.others, self.t, self.said, self.hidden, self.low = CAMERA, list(others), 0.0, [], False, 99.0
        self.wave = self.rng.uniform(0, 6.28, 2)

        def things(spec):
            geom = spec.body("cube").geoms[0]
            geom.size, geom.mass, geom.conaffinity = [HALF * self.long, HALF, HALF], 0.012 * self.long, 13
            for g in spec.geoms:
                if g.contype in (4, 8):         # the fingers
                    g.friction, g.priority, g.solref, g.solimp = [0.3, 0.005, 0.0001], 2, geom.solref, geom.solimp
            if more:
                more(spec)

        self.aim = Aim(None, short=SHORT)
        real = self.real(block)
        self.arm = SimArm(real, turn, table, friction=slip, creep=True, more=things, **dict(REAL, late=LATE.view(Late)))
        self.driver, self.body, self.table = SlideDriver(self.arm), self.arm.m.body("cube").id, table
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / "box.json"
            if tray:
                tray.save(f)
            self.push = Push(self.driver, lambda t: Reach(self.arm.low, self.arm.high, thing="cube", box=CUBE_BOX, tray=t and t.solid,
                                                          lid=t and t.slab), self.aim, player or Rule(), box=f, clock=lambda: self.t)
        self.push.box = None
        self.ends, self.coming, self.next, self.pictures, self.seen_in, self.off = Fingertip(), [], 0.0, 0, 0, []

    # What the arm's joints say and what the camera sees differ by what learn_aim.py found, and by a mm or two more that nobody knows
    def left(self, seen):
        return 1.5 * np.sin(np.asarray(seen) / 18 + self.wave)

    def real(self, seen):
        return np.asarray(seen, float) + self.aim.miss(np.asarray(seen, float)) + self.left(seen)

    def sees(self, real):
        seen = np.asarray(real, float)
        for _ in range(12):
            seen = seen + real - self.real(seen)
        return seen

    def where(self):
        """The block: x, y as the camera places it, and its turn."""
        b = self.arm.d.body("cube")
        return np.array([*self.sees(b.xpos[:2] * 1000), np.arctan2(b.xmat[3], b.xmat[0])])

    def off_by(self):
        return float(np.hypot(*(self.where()[:2] - self.goal)))

    def block(self):
        x, y, turn = self.where()
        c = np.array([x, y])
        return Block(self.kind, c, turn % SHAPES[self.kind][1], 0.95, c + SHAPES[self.kind][0], "green")

    def step(self):
        p = self.push
        self.t += DT
        self.driver.step(self.t, DT)
        k = round(self.t / DT)
        if k % 5 == 0 and (p.state != "working" or p.doing.startswith("Looking")):
            away = np.abs(self.driver.angles - HOME)[:5].max() < 0.1
            p.see_all(self.t, [*self.others, *([] if self.hidden else [self.block()])] if away else [], CAMERA * 1000, away)
        p.now = self.t
        if self.t >= self.next:
            self.next = self.t + 1 / 7
            if p.wanted(self.t):
                share = 0.0 if self.hidden else self.shows()
                self.pictures, self.seen_in = self.pictures + p.sliding, self.seen_in + (p.sliding and share >= GAME["SEEN_FROM"])
                if share >= GAME["SEEN_FROM"]:
                    self.coming.append((self.t + self.rng.uniform(0.2, 0.3), self.t, self.where() + self.rng.normal(size=3) * (0.6, 0.6, 0.015), share))
        while self.coming and self.coming[0][0] <= self.t:
            _, taken, seen, share = self.coming.pop(0)
            if p.wanted(taken):
                p.sighted(seen, taken, share)
        p.tick()
        if p.state == "working":
            self.low = min(self.low, min(self.ends.ends(self.arm.d.qpos[self.arm.adr])) - self.table)
        if p.note and (not self.said or self.said[-1] != p.note):
            self.said.append(p.note)

    def run(self, seconds, until=None):
        end = self.t + seconds
        while self.t < end:
            self.step()
            if until and until():
                return True
        return until is None

    def go(self, press=True):
        """Click the block, the spot, and G."""
        p = self.push
        self.run(5, lambda: p.blocks and self.driver.settled())
        b = self.where()[:2]
        p.click(push.lifted(b, 12.5, CAMERA * 1000))
        if p.chosen is not None:
            p.click(self.goal)
        if press and p.goal is not None:
            p.go()
        return p.state == "working"

    def done(self, seconds=90):
        self.run(seconds, lambda: self.push.state != "working")
        return self.push.state

    def story(self):
        return (f"{self.off_by():.1f} mm off, {getattr(self.push, 'spent', 0):.1f} s of pushing, {self.t:.0f} s in all, seen in {self.seen_in} of {self.pictures} "
                f"pictures, table {self.arm.hit:.1f} N, lowest edge {self.low:.1f} mm over it. \"{self.push.note}\"")


def some(kind, cases, player=None, need=1.0):
    good = 0
    for k, (start, turn, goal, table) in enumerate(cases):
        b = Bench(kind, start, turn, goal, player() if player else None, table=table, seed=k)
        b.go()
        b.done()
        said = b.push.note
        good += b.off_by() < THERE * 1000 + 1
        ok = b.push.state == "ready" and b.arm.hit == 0 and np.abs(b.driver.angles - HOME)[:5].max() < 0.1
        check(ok, f"{kind} {np.hypot(*(start - goal)):.0f} mm, table {table:+.0f}: {b.story()}")
        number = [int(w) for w in said.split() if w.isdigit()]
        check(bool(number) and abs(number[0] - b.off_by()) < 1.6, "  and what it says is true")
    check(good >= need * len(cases), f"{good} of {len(cases)} within 10 mm (the rule isn't that good)")


CUBES = [(at(230, -30), 0.4, at(230, 0), 0.0), (at(210, 0), 0.0, at(265, -20), 4.0), (at(260, -45), 1.0, at(200, -25), -4.0)]
BARS = [(at(230, -30), 1.2, at(235, 5), 0.0), (at(215, 5), 1.6, at(255, -20), 4.0), (at(255, -10), 0.3, at(240, -45), -4.0)]


def cube():
    some("cube", CUBES, need=0.6)


def bar():
    some("bar", BARS, need=0.6)


def far():
    """Further than the player has learned: by places on the way."""
    some("cube", [(at(240, -48), 0.2, at(240, 10), 0.0)])


def trained():
    """With a trained player, if there is one. Only that it all runs: how good it is, is for push_check.py."""
    path = next((p for p in (*PLAYERS, *sorted(HERE.glob("**/player*.npz"))) if p.exists()), None)
    if path is None:
        print("  (no trained player here yet, so not checked with one)")
        return
    print(f"  {path}")
    some("cube", CUBES[:2], lambda: Player(path), 0)
    some("bar", BARS[:1], lambda: Player(path), 0)


def refuse():
    def other(kind, where, turn=0.0, colour="orange"):
        return Block(kind, np.array(where, float), turn, 0.95, where + SHAPES[kind][0], colour)

    def asks(says, what, **more):
        b = Bench(**more)
        b.go()
        q = b.driver.goal.copy()
        b.run(0.5)
        check(says in b.push.note and b.push.state == "ready" and np.array_equal(q, b.driver.goal), f"{what}: \"{b.push.note}\"")
        check("by hand" not in b.push.note, "  and nothing about moving the arm by hand")
    began = time.time()
    asks("too close to the arm", "a block at 165 mm", block=at(165, -20))
    asks("too far from the arm", "a block at 295 mm", block=at(295, -20))
    asks("too far to the left", "a block 20 deg left", block=at(230, 20))
    asks("too far from the arm", "a spot at 290 mm", goal=at(290, 0))
    asks("too far to the right", "a spot 57 deg right", goal=at(230, -57))
    b = Bench()
    b.go(False)
    check("already there" in b.push._why_not(b.push.chosen, b.where()[:2] + (9, 0)), "a spot 9 mm on: it's already there")
    asks("orange bar is in the way", "a bar halfway", others=[other("bar", at(230, -15), 1.0)])
    asks("orange cylinder is in the way", "a cylinder 30 mm beside the way", others=[other("cylinder", at(262, -15))])
    asks("in the way", "a cube right behind the spot", others=[other("cube", at(230, 9))])
    ways = np.array([(1, 1), (-1, 1), (-1, -1), (1, -1)])
    asks("box is in the way", "the box close to the spot", tray=Tray(at(240, 16) + ways * (50, 40)))
    b = Bench(others=[other("cube", at(230, 40)), other("cylinder", at(120, -60)), other("bar", at(320, -30))],
              tray=Tray(at(275, 50) + ways * (50, 40)))
    check(b.go(), f"but things further away don't matter {b.push.note}")
    for kind in ("cylinder", "lying cylinder", "standing bar"):
        b = Bench()
        b.kind, b.block = kind, lambda kind=kind: other(kind, at(230, -30))
        b.go()
        check("only push cubes and lying bars" in b.push.note and b.push.state == "ready", f"a {kind}: \"{b.push.note}\"")
    b = Bench()
    b.push.table = "Measure the table first"
    b.go()
    b.push.go()
    check("Measure" in b.push.note and b.push.state == "ready", "nor before the table has been measured")
    b = Bench()
    b.driver.torque = False
    b.go()
    check("motors on" in b.push.note and b.push.state == "ready", "nor with the motors off")
    p = Bench(tray=Tray(at(240, 60) + ways * (50, 40))).push
    p.camera, was = CAMERA * 1000, p.tray
    p.new_box()
    first = p.clicking_box
    p.undo()
    check(first and p.tray is was and not p.clicking_box, "X, Backspace: the old box")
    p.new_box(), p.new_box()
    check(p.tray is None and not p.clicking_box and "No box" in p.note, "X twice: no box")
    p.new_box()
    for corner in at(240, 60) + ways * (50, 40):
        p.click(push.lifted(corner, 48, CAMERA * 1000))
    check(p.tray is not None and np.abs(p.tray.centre - at(240, 60)).max() < 1, f"X, then 4 corners: a new box. \"{p.note}\"")
    print(f"       {time.time() - began:.0f} s")


def stop():
    b = Bench()
    p, d = b.push, b.driver
    b.go()
    b.run(20, lambda: p.sliding)
    b.run(1.5)
    d.stop()                                    # as loop() does on Space
    p.stop()
    was, block, tip = d.goal.copy(), b.where(), b.arm.d.site("tip").xpos * 1000
    tip = tip.copy()
    b.run(2)
    moved = np.hypot(*(b.arm.d.site("tip").xpos[:2] * 1000 - tip[:2]))
    check(p.state == "stopped" and np.array_equal(was, d.goal) and d.torque and not d.follow and not d.route, f"Space: told to stay right there. \"{p.note}\"")
    check(moved < 4 and b.arm.hit == 0, f"  and it holds: {moved:.1f} mm further after 2 s, block {np.hypot(*(b.where() - block)[:2]):.1f} mm, table {b.arm.hit:.1f} N")
    p.go()
    check(p.state == "stopped" and "B" in p.note, "  G does nothing until B")
    block = b.where()
    p.go_back()
    b.done()
    check(p.state == "ready" and b.arm.hit == 0 and np.abs(d.angles - HOME)[:5].max() < 0.1, f"  B: back to rest, block {np.hypot(*(b.where() - block)[:2]):.1f} mm along")
    for when, until in (("coming down", lambda: p.doing.startswith("Coming down") and p._where(d.goal)[2] < 40), ("going up", lambda: p.doing == "Going up")):
        b = Bench()
        p, d = b.push, b.driver
        b.go()
        b.run(60, until)
        d.stop()
        p.stop()
        was = d.goal.copy()
        b.run(1)
        check(p.state == "stopped" and np.array_equal(was, d.goal), f"Space while {when}: the same")


def hidden():
    b = Bench()
    p = b.push
    b.go()
    b.run(20, lambda: p.sliding)
    b.run(1.0)
    b.shows, start = (lambda: 0.0), b.t
    b.run(5, lambda: not p.sliding)
    check(p.ended == push.HIDDEN and 1.2 < b.t - start < 2.0 and p.state == "working", f"can't see it: stops pushing after {b.t - start:.1f} s, and goes up")
    b.run(20, lambda: p.doing.startswith("Looking"))
    del b.shows
    b.run(20, lambda: p.sliding)
    check(p.sliding, "  looks, and comes down again")
    b.done()
    check(p.state == "ready" and b.off_by() < 11 and b.arm.hit == 0, f"  and finishes: {b.story()}")
    b = Bench(block=at(250, -48), goal=at(240, 11))
    p, downs, was = b.push, 0, False
    b.go()
    b.shows = lambda: 0.0
    while p.state == "working" and b.t < 150:
        b.step()
        downs, was = downs + (p.sliding and not was), p.sliding
    check(downs == 1 + push.LOOKS and p.state == "ready" and "couldn't see it" in p.note, f"never sees it: comes down {downs} times, then \"{p.note}\"")


def gone():
    b = Bench()
    p = b.push
    b.go()
    b.run(20, lambda: p.sliding)
    b.run(1.0)
    b.hidden, b.arm.d.qpos[b.arm.m.joint(b.arm.m.body("cube").jntadr[0]).qposadr[0]:][:2] = True, (0.5, 0.5)
    b.done()
    check(p.state == "ready" and "gone" in p.note and b.arm.hit == 0, f"taken away: \"{p.note}\" after {b.t:.0f} s")
    check(p.chosen is None and p.goal is None, "  and it doesn't stay chosen")


def shoved():
    b = Bench(goal=at(230, 5))
    p = b.push
    b.go()
    b.run(20, lambda: p.sliding)
    b.run(20, lambda: b.off_by() < 65)
    a = b.arm.d.qpos[b.arm.m.joint(b.arm.m.body("cube").jntadr[0]).qposadr[0]:]
    way = b.goal - b.where()[:2]
    a[:2] += np.array([way[1], -way[0]]) / np.hypot(*way) * 0.040
    mujoco.mj_forward(b.arm.m, b.arm.d)
    b.done()
    check(p.state == "ready" and b.off_by() < 11 and b.arm.hit == 0, f"shoved 40 mm aside halfway: {b.story()}")


def stuck():
    """Something the camera doesn't know of, that doesn't move: it goes up and back by itself, and says so."""
    def wall(spec):
        body = spec.worldbody.add_body(name="wall", pos=[*at(238, -18) / 1000, 0.03])
        body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.05, 0.004, 0.03], contype=0, conaffinity=13)      # not in the block's way
    b = Bench(more=wall)
    b.go()
    b.done()
    p = b.push
    check(p.state == "ready" and b.arm.hit == 0 and np.abs(b.driver.angles - HOME)[:5].max() < 0.1 and p.note.count("Not quite") and any(w in p.note for w in ("in the fingers' way", "on top of something")),
          f"something in the way: {b.story()}")
    b = Bench()
    p, guard = b.push, b.driver.guard
    b.go()
    b.run(20, lambda: p.sliding)
    b.run(1.0)
    b.driver.guard = lambda q: guard(q) - 5.0
    b.run(1.0, lambda: not p.sliding)
    b.driver.guard = guard
    b.done()
    check(p.state == "ready" and "too close to the table" in p.note and np.abs(b.driver.angles - HOME)[:5].max() < 0.1, f"too low while pushing: {b.story()}")


def env():
    """push_env.py's own frame() and still(), with numpy for JAX: they only use what both have."""
    names = dict(GAME, jp=np)
    for part in ast.parse((HERE / "push_env.py").read_text(encoding="utf8")).body:
        if isinstance(part, ast.FunctionDef) and part.name in ("frame", "still"):
            exec(compile(ast.Module([part], []), "push_env.py", "exec"), names)
    return names["frame"], names["still"]


def same():
    """What the player gets, against what push_env.py would have made of the same situation."""
    frame, still = env()
    rng, n = np.random.default_rng(3), GAME["FRAMES"] * GAME["FRAME"] + GAME["STILL"]
    layers = [(rng.normal(size=(n, 24)) / 8, rng.normal(size=24)), (rng.normal(size=(24, 2)) / 8, np.zeros(2))]

    class Both:
        """The rule moves the arm, and a player that answers something else for every other input is asked as well."""
        def __init__(self):
            self.rule, self.net = Rule(), Player.__new__(Player)
            self.net.layers, self.net.many, self.rows = layers, GAME["FRAMES"], []

        def start(self):
            self.rule.start()
            self.net.start()

        def __call__(self, *what):
            self.net(*what)
            self.rows.append(([np.array(v, float) for v in what], self.net.last.copy()))
            b = self.bench
            self.true.append((b.sees(b.arm.d.site("tip").xpos[:2] * 1000) / 1000, b.where() / (1000, 1000, 1), b.t))
            return self.rule(*what)
    both = Both()
    b = both.bench = Bench("bar", *BARS[0][:3], both)
    both.true = []
    b.go()
    b.done()
    frames, last, worst = None, np.zeros(2), 0.0
    for (tip, seen, told, goal, age, long), action in both.rows:
        now = frame(tip, seen, goal, long)
        frames = np.tile(now, (GAME["FRAMES"], 1)) if frames is None else np.concatenate([now[None], frames[:-1]])
        x = np.concatenate([frames.ravel(), still(tip, seen, told, last, age, long)])
        for w, c in layers[:-1]:
            x = x @ w + c
            x = np.where(x > 0, x, np.exp(np.minimum(x, 0)) - 1)
        last = np.clip(x @ layers[-1][0] + layers[-1][1], -1, 1)
        worst = max(worst, np.abs(last - action).max())
    check(worst < 1e-9 and len(both.rows) > 20, f"frame() and still() give exactly the same for {len(both.rows)} decisions ({worst:.0e} off)")
    tips = np.array([r[0][0] for r in both.rows])
    off = np.hypot(*(tips - np.array([t[0] for t in both.true])).T) * 1000
    check(off.max() < 1000 * GAME["ASTRAY"], f"the fingertips are where the camera would place them within {np.median(off):.1f} mm, {off.max():.1f} at most")
    without = np.hypot(*(np.array([b.real(t * 1000) for t in tips]) - tips * 1000).T)
    check(off.max() < without.min(), f"  (without Aim: {without.min():.1f} to {without.max():.1f})")
    ages = np.array([r[0][4] for r in both.rows])
    fresh = ages[ages < 0.45]
    check(0.19 < np.median(fresh) < 0.40, f"ages: {np.median(fresh):.2f} s typically, {ages.max():.2f} at most; {len(both.rows) / b.push.spent:.1f} decisions a second")
    late = [np.hypot(*(r[0][1][:2] - true[1][:2])) * 1000 for r, true in zip(both.rows, both.true)]
    check(all(r[0][5] == 2 for r in both.rows) and np.hypot(*(both.rows[0][0][3] * 1000 - b.goal)) < 1e-6 and np.median(late) < 15,
          f"the block, the spot and how long it is, in m; the block is {np.median(late):.1f} mm from where it is by then")
    told = np.array([r[0][2] for r in both.rows])
    step = np.hypot(*np.diff(told, axis=0).T) / GAME["DT"]
    check(step.max() < GAME["SPEED"] * 1.42 and np.degrees(b.push.most) < 45.5, f"told to go {step.max() * 1000:.0f} mm/s at most, no joint over {np.degrees(b.push.most):.0f} deg/s")
    aim, worst = Aim(by_eye=HERE.parent / "cv" / "aim.json", short=SHORT), 0.0
    b.push.aim, wide = aim, [at(r, w) for r in (155, 200, 250, 305) for w in (-60, -20, 22)]
    worst = max(np.hypot(*(b.push._seen(b.push._real(p)) - p)) for p in wide)
    check(worst < 0.05, f"there and back with the real arm's own correction: {worst:.3f} mm off. Up to {max(np.hypot(*aim.miss(p)) for p in wide):.0f} mm of it")


def pictures():
    """The camera's thread and the recording, with drawn pictures from a made-up phone, and the arm drawn where it was when they were taken."""
    from find_markers import MarkerFinder, Table
    from find_object import camera_position
    from test_find_blocks_pictures import phone, picture_of
    P = phone(1440)
    fit = Table(P[:, [0, 1, 3]], {i: 0.0 for i in range(4)}, 0)

    class Finder(MarkerFinder):
        """There are no markers in made-up pictures. Now and then it finds none, as in real ones."""
        n = 0

        def detect(self, picture):
            Finder.n += 1
            return {} if Finder.n % 5 == 0 else {i: np.zeros((4, 2)) for i in self.centres}

        def fit(self, found):
            return fit if found else None

    class Cam:
        def __init__(self):
            self.number, self.when, self.picture = 0, None, None

        def put(self, picture, when):
            self.number, self.when, self.picture = self.number + 1, when, picture

        def age(self):
            return None if self.when is None else b.t - self.when

        def read(self, after=0):
            return (self.picture, self.number) if self.number > after else (None, after)
    b = Bench()
    p, cam = b.push, Cam()
    p.sighted, real = (lambda *_: None), p.sighted         # only what the pictures say counts
    eye = Eye(cam, p, clock=lambda: b.t)
    eye.finder, camera = Finder(), camera_position(fit, (1920, 1080))
    b.camera = camera / 1000
    b.go()
    errors, coming, pics, start = [], [], 0, time.time()
    with tempfile.TemporaryDirectory() as tmp:
        record, saved = PushRecorder(Path(tmp) / "pushes"), None
        while p.state == "working" and b.t < 60:
            b.step()
            if p.wanted(b.t) and b.t > pics:
                pics = b.t + 1 / 7
                x, y, turn = b.where()
                picture = picture_of(P, [("cube", (x, y), np.degrees(turn))])
                for part in eye.follower.arm.outlines(b.driver.angles, camera):
                    cv2.fillConvexPoly(picture, fit.pixel(part.reshape(-1, 2)).round().astype(np.int32), (32, 34, 36))
                coming.append((b.t + push.PICTURE, picture))
                errors.append((b.t, x, y))
            while coming and coming[0][0] <= b.t:
                cam.put(coming.pop(0)[1], b.t)
                p.sighted = real
                eye.look()
                p.sighted = lambda *_: None
            if p.doing.startswith("Looking"):
                saved = saved or p.decisions.copy()
            if round(b.t / DT) % 5 == 0:
                record(b.t, np.zeros((40, 30, 3), np.uint8), p, fit)
        record(b.t, None, p, fit)
        record.close()
        folder = next((Path(tmp) / "pushes").glob("2*"))
        rows = [json.loads(line) for line in open(folder / "joints.jsonl")]
        ignored = (Path(tmp) / "pushes" / ".gitignore").read_text() == "*\n"
    check(p.state == "ready" and b.off_by() < 11, f"by pictures only: {b.story()}")
    decided = [r["decision"] for r in rows if "decision" in r]
    t, x, y = np.array(errors).T
    off = []
    for d in decided:
        if d["age"] < 0.4:
            when = d["t"] - d["age"]
            off.append(np.hypot(np.interp(when, t, x) - d["seen"][0] * 1000, np.interp(when, t, y) - d["seen"][1] * 1000))
    check(np.median(off) < 2 and np.max(off) < 7, f"  the block was where it says, when it says: {np.median(off):.1f} mm off, {np.max(off):.1f} at most. "
          f"{eye.none} of {len(eye.took)} pictures without it")
    check(ignored and "start" in rows[0] and any("push" in r for r in rows) and any("end" in r for r in rows) and len(decided) > 20
          and {"tip", "seen", "age", "action", "goal", "told"} <= set(decided[0]) and any("picture" in r for r in rows),
          f"  the recording has {len(decided)} decisions, the pictures, the spot and how it ended")
    p.chosen, p.goal = b.block(), b.goal
    shown = picture_of(P, [])
    draw_all(shown, p, fit, camera, 1.0)
    p.state = "working"
    draw_all(shown, p, fit, camera, 1.0)
    check(push.beside(cv2.resize(shown, None, fx=0.5, fy=0.5), [p.headline(), (p.note, push.WHITE)]).shape[0] == 960, "  and it can be drawn")


def window():
    """All of it as it runs for real: loop() with its threads, in real time, with clicks and keys. Only the window itself, the phone and
    the arm are made up."""
    import threading
    from types import SimpleNamespace
    from find_markers import MarkerFinder, Table
    from find_object import camera_position
    from test_find_blocks_pictures import phone, picture_of
    P = phone(1440)
    fit, camera = Table(P[:, [0, 1, 3]], {i: 0.0 for i in range(4)}, 0), camera_position(Table(P[:, [0, 1, 3]], {}, 0), (1920, 1080))
    finder = MarkerFinder()
    finder.detect, finder.fit = lambda picture: MarkerFinder.detect(finder, picture) or {i: np.zeros((4, 2)) for i in finder.centres}, lambda found: fit
    b = Bench()
    p, d, now = b.push, b.driver, time.monotonic
    p.clock_now, p.log = now, lambda text: None

    class Cam:
        number, when, picture, status = 0, None, None, ""

        def age(self):
            return None if self.when is None else now() - self.when

        def read(self, after=0):
            return (self.picture.copy(), self.number) if self.number > after else (None, after)

        def run(self):
            while running:
                start, (x, y, turn), q = now(), b.where(), d.angles.copy()
                picture = picture_of(P, [("cube", (x, y), np.degrees(turn))])
                for part in artist.outlines(q, camera) if np.abs(q - HOME)[:5].max() > 0.1 else ():
                    cv2.fillConvexPoly(picture, fit.pixel(part.reshape(-1, 2)).round().astype(np.int32), (32, 34, 36))
                time.sleep(max(0, start + push.PICTURE - now()))
                self.picture, self.when, self.number = picture, now(), self.number + 1
    cam, running = Cam(), True
    stepper, eye = push.Stepper(p), Eye(cam, p)
    eye.finder, artist = finder, push.Follower().arm
    shows, mouse, start, given, said, waits = [], [], now(), [], [], []

    def key(_):
        """What a person would do: click the block, the spot, G, and Esc at the end."""
        time.sleep(0.015)
        waits.append(now())
        if not shows or now() - start > 55:
            return 27 if now() - start > 55 else -1
        scale = shows[-1].shape[0] / 1920
        step = len(given)
        if step == 0 and p.blocks or step == 1 and p.chosen is not None:
            given.append(now())
            spot = push.lifted(p.blocks[0].centre, 12.5, camera) if step == 0 else b.goal
            mouse[0](cv2.EVENT_LBUTTONDOWN, *(fit.pixel(np.atleast_2d(spot))[0] * scale), 0, None)
        elif step == 2 and p.goal is not None:
            given.append(now())
            return ord("g")
        elif step == 3 and p.state != "working":
            return 27
        return -1
    fake = SimpleNamespace(**{k: getattr(cv2, k) for k in dir(cv2) if not k.startswith("__")})
    fake.namedWindow, fake.waitKeyEx, fake.getWindowProperty = lambda *a: None, key, lambda *a: 1
    fake.imshow, fake.setMouseCallback = lambda _, picture: shows.append(picture), lambda _, f: mouse.append(f)
    push.cv2, push.waiting = fake, lambda cam: np.zeros((10, 10, 3), np.uint8)
    sys.setswitchinterval(0.001)
    with tempfile.TemporaryDirectory() as tmp:
        push.PushRecorder.__init__.__defaults__ = (Path(tmp) / "pushes",)
        threads = d, stepper, eye, threading.Thread(target=cam.run, daemon=True)
        for t in threads:
            t.start()
        try:
            push.loop(cam, finder, d, p, stepper)
        finally:
            running = eye.running = stepper.running = d.running = False
            for t in threads:
                t.join(2)
        rows = [json.loads(line) for f in Path(tmp).glob("pushes/2*/joints.jsonl") for line in open(f)]
    push.cv2 = cv2
    check(stepper.error is None and p.state == "ready" and b.arm.hit == 0 and p.note.startswith(("Done", "Not quite")), f"in real time, as it runs for real: {b.story()}")
    made = [r["decision"] for r in rows if "decision" in r]
    if not made:
        check(False, "no decisions were recorded")
        return
    gaps, ages = np.diff([m["t"] for m in made]), np.array([m["age"] for m in made])
    gaps = gaps[gaps < 1]
    check(abs(np.mean(gaps) - 0.1) < 0.01 and np.percentile(gaps, 95) < 0.16, f"  a decision every {np.mean(gaps):.3f} s, {np.percentile(gaps, 95):.2f} at most in 95 %")
    check(np.median(ages[ages < 0.6]) < 0.45, f"  ages {np.median(ages[ages < 0.6]):.2f} s typically. A picture takes the thread {np.median(eye.took) * 1000:.0f} ms, {eye.none} of "
          f"{len(eye.took)} without the block")


PARTS = [cube, bar, far, refuse, stop, hidden, gone, shoved, stuck, same, pictures, window, trained]


def main():
    if len(sys.argv) == 2:
        cv2.setNumThreads(1)
        next(p for p in PARTS if p.__name__ == sys.argv[1])()
        return bool(fails)
    names = sys.argv[1:] or [p.__name__ for p in PARTS]

    def one(name):
        start = time.time()
        r = subprocess.run([sys.executable, __file__, name], capture_output=True, text=True, encoding="utf8")
        print(f"{name}, {time.time() - start:.0f} s\n{r.stdout}{r.stderr[-1500:]}", flush=True)
        return r.returncode
    with ThreadPoolExecutor(4) as pool:
        wrong = [n for n, bad in zip(names, pool.map(one, names)) if bad]
    print("All good." if not wrong else f"WRONG: {', '.join(wrong)}")
    return bool(wrong)


if __name__ == "__main__":
    sys.exit(main())
