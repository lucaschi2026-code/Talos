"""Check slide.py on a simulated arm with real physics: circles and zigzags at full speed over the whole area.

    control\\run.bat ..\\rl\\test_slide.py

The fingertips must stay within a few mm of the height, never touch the table (also when it's 4 mm higher than thought), follow the
wanted path, and no joint may be told to go faster than 45 deg/s. 15 s, on 4 cores.
"""

import sys
import time
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "cv"), str(HERE.parent / "control")]
from reach import CUBE_BOX, ELBOW, JAW, PAN, Reach  # noqa: E402
from slide import EVERY, FASTEST, GAME, HEIGHT, REACH, WAYS, Slide, SlideDriver  # noqa: E402
from test_pick import DT, SimArm  # noqa: E402
from touch_markers import Fingertip  # noqa: E402



class Late(np.ndarray):
    """s for each joint, where SimArm expects one number."""
    def __bool__(self):
        return True


# How late each joint is, s, from the goals and angles in the recordings of 2026-12-27 and 28, less 0.03 for the sim's own. The shoulder
# trails 0.04 more than the wrist flex: sliding in or out, that alone lowers or lifts the fingertips a few mm
LATE = np.array([0.115, 0.110, 0.093, 0.068, 0.093, 0.080])
REAL = dict(soft=60.0, sticky=0.35, late=LATE.view(Late))          # hangs and sticks like the real arm: test_sort_blocks.AS_REAL
SPEED = GAME["SPEED"]           # m/s


def polar(r, way):
    return np.array([r * np.cos(way), r * np.sin(way)])


def circles():
    """Two of them, the biggest that fit."""
    for way in (WAYS[0] + 0.33, WAYS[1] - 0.33):
        for a in np.linspace(0, 2 * np.pi, 80):
            yield polar(np.mean(REACH), way) + 0.99 * np.ptp(REACH) / 2 * np.array([np.cos(a), np.sin(a)])


def zigzag():
    """In and out, from one side to the other, corner to corner."""
    for k, way in enumerate(np.linspace(*WAYS, 9)):
        yield polar(REACH[k % 2], way)


def arcs():
    """Along the outer edge, the middle, and the inner edge."""
    for k, r in enumerate((REACH[1], np.mean(REACH), REACH[0])):
        for way in np.linspace(*WAYS[::-1 if k % 2 else 1], 30):
            yield polar(r, way)


def along(corners, speed):
    """Places 0.1 s apart along these corners."""
    corners = np.array(list(corners))
    far = np.append(0, np.cumsum(np.hypot(*np.diff(corners, axis=0).T)))
    s = np.arange(0, far[-1], speed * EVERY)
    return np.column_stack([np.interp(s, far, c) for c in corners.T])


class Track:
    """The simulated arm with a Slide, step by step."""
    def __init__(self, arm):
        self.arm, self.t = arm, 0.0
        self.driver = SlideDriver(arm)
        self.slide = Slide(self.driver, Reach(arm.low, arm.high, thing="cube", box=CUBE_BOX))

    def step(self):
        self.t += DT
        self.driver.step(self.t, DT)
        self.slide.tick()

    def until(self, done, most=40.0):
        end = self.t + most
        while not done() and self.t < end:
            self.step()
        return done()


def timed(f, took):
    def g(*args):
        t = time.perf_counter()
        try:
            return f(*args)
        finally:
            took.append(time.perf_counter() - t)
    return g


def run(case):
    name, path, arm = case
    arm = dict(arm, late=np.asarray(arm["late"]).view(Late))       # it doesn't survive the trip to another process
    b, ends, rows, took = Track(SimArm((500, 400), **arm)), Fingertip(), [], []
    s, places = b.slide, along(path(), SPEED)
    s.place_blocks([])
    s.begin(places[0])
    down = b.until(lambda: s.sliding or s.state != "working")
    if not s.sliding:
        return dict(name=name, note=s.note or f"didn't come down {down}", went=0.0)
    came, told = b.t, []
    to, b.driver.follow, b.driver.watch = (timed(f, took) for f in (s.to, s._follow, s._watch))
    for p in places:
        told.append(to(p) * 1000)
        for _ in range(round(EVERY / DT)):
            b.step()
            q = b.arm.d.qpos[b.arm.adr]
            rows.append([*(b.arm.d.site("tip").xpos * 1000), min(ends.ends(q)), *b.driver.angles[:JAW]])
        if not s.sliding:
            break
    note, went, hit = s.note, len(told) / len(places), b.arm.hit
    rows, told = np.array(rows), np.array(told)
    t, given = DT * np.arange(1, len(rows) + 1), EVERY * np.arange(len(told))
    off = {}
    for late in np.arange(0, 0.41, 0.02):           # told at `given`, the fingertips are there `late` after that
        want = np.column_stack([np.interp(t - late, given, c) for c in told.T])
        off[late] = np.hypot(*(rows[:, :2] - want).T)[25:]
    late = min(off, key=lambda k: off[k].mean())
    asked = np.hypot(*(told - places[:len(told)] * 1000).T)
    s.finish()
    up = b.until(lambda: s.state != "working")
    table = arm.get("table", 0.0)
    speeds = np.abs(np.diff(rows[:, 4:], axis=0)).max(axis=0) / DT
    return dict(name=name, note=note, went=went, hit=max(hit, b.arm.hit), height=rows[:, 2] - HEIGHT, clear=rows[:, 3].min() - table, late=late,
                off=off[late], short=asked, joint=np.degrees(s.most), real=np.degrees(speeds), took=np.array(took), soft=arm["soft"], up=up and s.state == "ready", after=s.note,
                seconds=came)


CASES = [(f"{path.__name__}, {how}", path, dict(REAL, **arm))
         for path in (zigzag, circles, arcs)
         for how, arm in (("as real", {}), ("table 4 mm higher than thought", dict(table=4.0)), ("twice as floppy", dict(soft=30.0)),
                      ("a shoulder that trails 0.02 s more", dict(late=LATE + [0, 0.02, 0, 0, 0, 0])))]


def blocked():
    """Something that doesn't move in its way: it must stop, and not push hard."""
    def wall(spec):
        body = spec.worldbody.add_body(name="wall", pos=[0.230, 0, 0.03])
        body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.1, 0.01, 0.03], contype=0, conaffinity=13)
    b = Track(SimArm((500, 400), more=wall, **dict(REAL, late=LATE.view(Late))))
    s, at, most = b.slide, np.array([0.230, -0.1]), 0.0
    s.place_blocks([])
    s.begin(at)
    b.until(lambda: s.sliding or s.state != "working")
    came, wall = b.t, b.arm.m.body("wall").geomadr[0]
    while s.sliding and b.t < came + 5:
        at = s.to(at + (0, SPEED * EVERY))
        for _ in range(round(EVERY / DT)):
            b.step()
            f, all_of_it = np.zeros(6), 0.0
            for i in range(b.arm.d.ncon):
                if wall in b.arm.d.contact[i].geom:
                    mujoco.mj_contactForce(b.arm.m, b.arm.d, i, f)
                    all_of_it += f[0]
            most = max(most, all_of_it)
    ok = "in the fingers' way" in s.note and most < 15 and b.arm.hit == 0
    return ok, f"a wall in its way: \"{s.note}\" after {b.t - came:.1f} s, pushed with {most:.0f} N"


def main():
    start = time.time()
    ok, what = blocked()
    print(f"  {'ok  ' if ok else 'FAIL'} {what}", flush=True)
    wrong = not ok
    with Pool(4) as pool:
        for r in pool.imap(run, CASES):
            if r["went"] < 1:
                print(f"  FAIL {r['name']}: stopped after {100 * r['went']:.0f} %: {r['note']}  "
                      f"{r.get('hit', 0):.1f} N on the table", flush=True)
                wrong += 1
                continue
            h, off = r["height"], r["off"]
            ok = r["hit"] == 0 and np.abs(h).max() < 5 and r["joint"] <= np.degrees(FASTEST) + 0.5 and off.max() < (10 if r['soft'] > 50 else 15) and r["up"] \
                and np.percentile(r["took"], 99) < 0.005
            wrong += not ok
            print(f"  {'ok  ' if ok else 'FAIL'} {r['name']}: height {h.min():+.1f} to {h.max():+.1f} mm, lowest edge {r['clear']:.1f} mm "
                  f"over the table ({r['hit']:.1f} N). {r['late']:.2f} s late, then {off.mean():.1f} mm off the path, {off.max():.1f} at most. "
                  f"Joints told {r['joint']:.0f} deg/s at most, went {r['real'].max():.0f}. Held back by that up to {r['short'].max():.1f} mm. "
                  f"{1000 * np.median(r['took']):.2f} ms a time, {1000 * r['took'].max():.1f} at most"
                  + ("" if r["up"] else ". NOT UP: " + r["after"]), flush=True)
    print(f"{'All good' if not wrong else f'{wrong} WRONG'}, in {time.time() - start:.0f} s")
    return wrong


if __name__ == "__main__":
    sys.exit(main())
