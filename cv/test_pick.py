"""Check the grab-and-place program on a simulated arm with real physics: it sags, its motors are only as
strong as the real ones' torque limits, and the cube can slip, slide or get landed on.

    control\\run.bat ..\\cv\\test_pick.py [part]

part: spots, low, high, near, over, table, sticky, gentle, grabs, stops or misses, to run just one. All of them takes several minutes one after
the other, so run the parts at the same time.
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
from aim_test import Driver  # noqa: E402
from find_blocks import Block  # noqa: E402
from joints import NAMES, SIM_MODEL, load_calibration, to_rad  # noqa: E402
import pick  # noqa: E402
import table as tables  # noqa: E402
from pick import CLOSES, HOLDING, OPEN, OPENS, SPOTS, Aim, Pick, unit  # noqa: E402
from reach import CUBE_BOX, ELBOW, JAW, PAN, Reach  # noqa: E402

fails = []
HOME = np.radians([70, -50, 85, 70, 0, 10.0])
CAMERA = np.array([190, -233, 562.0])
DT = 0.02
STICKY = 0.35       # N m: joint friction. With it they settle about 0.8 deg to either side, depending on the way they came
joints = [load_calibration()["joints"][n] for n in NAMES]
LIMITS = np.array([sorted((to_rad(j["min"], j["direction"]), to_rad(j["max"], j["direction"]))) for j in joints])
STRONG = np.array([40, 70, 50, 40, 30, OPENS]) / 100 * 2.94     # N m: real_arm.TORQUE_PCT of stall


def check(ok, what):
    print(("  ok   " if ok else "  FAIL ") + what, flush=True)
    if not ok:
        fails.append(what)


class SimArm:
    """RealArm's methods, on the sim's physics. Soft joints, so it sags a few mm like the real one."""

    def __init__(self, cube, turn=0.0, table=0.0, friction=0.3, soft=25.0, sticky=STICKY, creep=False, mass=0.010, more=None, late=0.0):
        """more(spec): adds other things to the table. late: s, how far the servos trail behind what they're told."""
        spec = mujoco.MjSpec.from_file(str(SIM_MODEL))
        body = spec.worldbody.add_body(name="cube", pos=[cube[0] / 1000, cube[1] / 1000, table / 1000 + 0.0126],
                                       quat=[np.cos(turn / 2), 0, 0, np.sin(turn / 2)])
        body.add_freejoint()
        body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.0125] * 3, mass=mass, contype=2, conaffinity=5,
                      condim=4, friction=[friction, 0.005, 0.0001], priority=1,
                      solref=[0.003, 1], solimp=[0.98, 0.999, 0.0005, 0.5, 2])     # hard: the squeeze is 50x its weight
        spec.geom("table").pos[2] = table / 1000
        if more:
            more(spec)
        spec.option.timestep = 0.001
        if not creep:           # without this, MuJoCo lets a held thing slide slowly even where friction holds it
            spec.option.noslip_iterations = 5
        self.m = m = spec.compile()
        self.d = mujoco.MjData(m)
        self.adr = [m.joint(n).qposadr[0] for n in NAMES]
        m.actuator_gainprm[:6, 0], m.actuator_biasprm[:6, 1], m.actuator_biasprm[:6, 2] = soft, -soft, -1.0
        for n in NAMES[:JAW]:
            m.dof_frictionloss[m.joint(n).dofadr[0]] = sticky
        m.actuator_forcerange[:6] = np.column_stack([-STRONG, STRONG])
        self.low, self.high = LIMITS.T
        self.d.qpos[self.adr] = self.d.ctrl[:6] = HOME
        self.on, self.jammed, self.squeezed, self.late, self.told = True, None, 0.0, late, self.d.ctrl[:6].copy()
        self.hit, self.table_geom = 0.0, m.geom("table").id
        self.loose = {0, *m.jnt_bodyid[m.jnt_type == mujoco.mjtJoint.mjJNT_FREE]}      # what may lie on the table
        mujoco.mj_forward(m, self.d)

    def read(self):
        for _ in range(int(DT / self.m.opt.timestep)):
            if self.late:
                self.d.ctrl[:6] += (self.told - self.d.ctrl[:6]) * self.m.opt.timestep / self.late
            mujoco.mj_step(self.m, self.d)
            if self.jammed is not None:         # something holds this joint where it was
                self.d.qpos[self.adr[self.jammed[0]]], self.d.qvel[self.jammed[0]] = self.jammed[1], 0
        for i in range(self.d.ncon):            # N: how hard the arm hits the table
            pair = list(self.d.contact[i].geom)
            if self.table_geom in pair:
                pair.remove(self.table_geom)
                if self.m.geom_bodyid[pair[0]] not in self.loose:
                    f = np.zeros(6)
                    mujoco.mj_contactForce(self.m, self.d, i, f)
                    self.hit = max(self.hit, f[0])
        self.squeezed = max(self.squeezed, abs(self.d.actuator_force[JAW]) / 0.0294)
        return self.d.qpos[self.adr].copy(), self.d.actuator_force[:6] / 0.0294        # % of stall, like the servos

    def write(self, q):
        self.told = np.clip(q, self.low, self.high)
        if not self.late:
            self.d.ctrl[:6] = self.told

    def limit_jaw(self, percent):
        self.m.actuator_forcerange[JAW] = -percent * 0.0294, percent * 0.0294

    def torque_is_on(self):
        return self.on

    def hold(self):
        self.d.ctrl[:6] = self.told = self.d.qpos[self.adr].copy()

    @property
    def cube(self):
        """(where it is, mm; how high its middle is, mm; how far it's turned, rad, within a quarter)"""
        p, R = self.d.body("cube").xpos * 1000, self.d.body("cube").xmat.reshape(3, 3)
        return p[:2].copy(), p[2], np.arctan2(R[1, 0], R[0, 0]) % (np.pi / 2)


def wrong(xy):
    """What the camera makes of a place: a few mm short everywhere, worse to the right, like the real one."""
    x, y = xy
    return np.array([x - 7 + 0.03 * (x - 200), y + 2 + (0.09 * -y if y < 0 else -0.02 * y)])


class Bench:
    def __init__(self, cube=(195, 5), turn=0.3, out=None, table=0.0, sees=wrong, believe=lambda xy: 0.0, **arm):
        self.arm, self.t, self.sees = SimArm(cube, turn, table, **arm), 0.0, sees
        self.driver = Driver(self.arm)
        self.pick = Pick(self.driver, Reach(self.arm.low, self.arm.high, thing="cube", box=CUBE_BOX), Aim(out), believe)
        self.said, self.hidden, self.highest = [], False, 0.0

    def run(self, seconds, until=None):
        for k in range(int(seconds / DT)):
            self.t += DT
            self.driver.step(self.t, DT)
            at, up, turn = self.arm.cube
            self.highest = max(self.highest, up)
            if k % 5 == 0:
                away = np.abs(self.driver.angles - HOME)[:5].max() < 0.1 and not self.hidden
                self.pick.see(self.t, Block("cube", self.sees(at), turn, 0.95, np.zeros((4, 2))) if away else None,
                              CAMERA, True)
            self.pick.tick()
            if self.pick.note and (not self.said or self.said[-1] != self.pick.note):
                self.said.append(self.pick.note)
            if until and until(self.pick):
                return True
        return until is None

    def ready(self):
        return self.run(5, lambda p: p.cube is not None and self.driver.settled())


def spots(cases=((0.0, "level"),)):
    for table, tilt in cases:
        least = [99.0]
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "placed.json"
            b = Bench(out=out, table=table)
            b.ready()
            guard = b.driver.guard
            real = lambda p: least.append(guard(b.driver.angles) - table) or p.state != "working"
            b.pick.start(3 if table else len(SPOTS))
            b.run(900, real)
            tries = json.loads(out.read_text())["tries"] if out.exists() else []
            want = 3 if table else len(SPOTS)
            check(b.pick.state == "ready" and len(tries) == want,
                  f"table {tilt}: {len(tries)} of {want} grabbed and set down, {b.t / max(1, len(tries)):.0f} s each. "
                  f"Last: \"{b.pick.note}\"")
            check(b.arm.hit == 0 if table < 5 else b.arm.hit < 3, f"  {'the fingers never touch the table' if table < 5 else 'that far off, only a brush'} "
                  f"({b.arm.hit:.1f} N, {min(least):.1f} mm clear)")
            if not tries:
                continue
            true = b.arm.cube[0]
            check(np.hypot(*(true - tries[-1]["arm_mm"])) < 1.5,
                  f"  the squeezes know where it really is, within {np.hypot(*(true - tries[-1]['arm_mm'])):.1f} mm")
            check(b.arm.cube[1] - table < 14, "  it's left flat on the table")
            errors = [np.hypot(*(wrong(t["arm_mm"]) - t["camera_mm"])) for t in tries]
            check(max(errors) < 2.5, f"  so the camera's misses are measured within {max(errors):.1f} mm")
            print("       would have missed by, one after the other:", [t["would_miss_mm"] for t in tries], flush=True)


def low():
    spots(((-6.0, "6 mm lower than it thinks"),))


def high():
    spots(((6.0, "6 mm higher than it thinks"),))


def near():
    spots(((4.0, "4 mm higher than it thinks"),))


def over():
    """The jaw sliding over the cube's top, as on the real arm: it must notice, go lower and get it."""
    pick.LOW, was, heard = 20.0, pick.LOW, []
    b = Bench()
    b.pick.log = heard.append
    b.ready()
    b.pick.start()
    b.run(60, lambda p: p.state != "working" or p.doing.startswith("Setting"))
    pick.LOW = was
    check(any("trying again" in h for h in heard), "too high, it slides over the cube and notices")
    check(b.pick.doing.startswith("Setting") and b.arm.cube[1] > 28, "and gets it a little lower")


def table():
    """What it does about the table's height: measured or not, tilted, and wrong by more than it can clear."""
    b = Bench(believe="Measure the table first")
    b.ready()
    b.pick.start()
    check(b.pick.state == "ready" and "Measure" in b.pick.note, "it won't grab before the table has been measured")
    with tempfile.TemporaryDirectory() as tmp:
        f = Path(tmp) / "table.json"

        def why():
            try:
                return tables.measured(f)
            except tables.NotMeasured as e:
                return str(e)
        real = lambda x, y: -14 + 0.02 * (x - 200) - 0.03 * y
        spread = (170, 90), (170, -90), (240, 60), (240, -60), (205, 0)
        few = []
        for x, y in spread:
            few.append(not callable(why()))
            tables.add((x, y), 57, 57 - real(x, y), f)
        got = why()
        check(few == [True] * 4 + [False] and callable(got) and abs(got((180, -30)) - real(180, -30)) < 0.3,
              "fewer than four places aren't enough; with them all, a tilted table comes out right")
        noticed = []
        for x, y in spread:
            for typo in (-15, 15):
                tables.add((x, y), 57, 57 - real(x, y) + typo, f)
                noticed.append(len(tables.places(f)) == 5 and not callable(why()) and f"{x} forward" in why())
            tables.add((x, y), 57, 57 - real(x, y), f)
        check(all(noticed) and callable(why()), "a 15 mm typo at any of them is noticed, with where; measuring there again fixes it")
        old = json.loads(f.read_text())
        for p in old["places"]:
            p["time"] = "2026-12-20T10:00:00"
        f.write_text(json.dumps(old))
        tables.add((205, 0), 57, 57, f)
        check(len(tables.places(f)) == 1, "measurements from another day aren't mixed in")
        f.unlink()
        for x in (100, 160, 220, 280):
            tables.add((x, 0), 57, 57, f)
        check("in a line" in why(), "places all in a line aren't enough either")
        f.unlink()
        real = ((187.1, -64.1), -0.6), ((200.4, 55.1), -0.4), ((127.5, 144.6), 0.2), ((218.0, -144.7), 9.7), ((264.0, 92.6), 13.9)
        for (x, y), z in real:          # the real arm, 2026-12-25: it sags more the further it reaches
            tables.add((x, y), 57, 57 - z, f)
        got = why()
        check(callable(got) and max(abs(got(at) - z) for at, z in real) < 2.5 and abs(got((150, 0)) - got((190, 0))) < 1
              and np.shape(got(np.zeros((7, 3)))) == (7,), "an arm that sags with reach is understood, and close in isn't guessed lower")
        spots, caught, lower = np.array(pick.SPOTS), 0, 0.0
        for (x, y), z in real:
            for typo in (-20, -10, 10, 20):
                tables.add((x, y), 57, 57 - z + typo, f)
                caught += not callable(why())
                if callable(why()):         # not noticed: then it must not send the arm down into the table
                    lower = max(lower, (got(spots) - why()(spots)).max())
            tables.add((x, y), 57, 57 - z, f)
        check(caught >= 19 and lower < 3, f"typos there are noticed too ({caught} of 20), and the rest never aim it "
              f"more than {lower:.1f} mm lower")
        more = ((157, 5), -5.2), ((281, -2), 19.4)
        for (x, y), z in more:          # measured right after
            tables.add((x, y), 57, 57 - z, f)
        got = why()
        check(callable(got) and max(abs(got(at) - z) for at, z in real + more) < 4 and 0 < got((220, 0)) < 6,
              "and with two more places it sags steadily, from close in")
        for places in (((160, 0), 0), ((238, 0), 5)), (((160, 0), -3), ((238, 0), 7)):
            f.unlink()
            for (x, y), z in real + places:
                tables.add((x, y), 57, 57 - z, f)
            check(callable(why()), f"so does {places[0][1]} mm at 160 and {places[1][1]} at 238")
    for up in (9.0, 14.0):              # the table is this much higher than measured
        b = Bench(table=up)
        b.ready()
        b.pick.start()
        b.run(150, lambda p: p.state != "working")
        check(b.arm.hit < 6, f"table {up:.0f} mm higher than measured: {b.arm.hit:.1f} N at most, \"{b.pick.note}\"")
    b = Bench(cube=(170, 110))
    b.ready()
    way = b.pick._ways(np.array([200, 0]), 0.0, 0.0)[0]
    q = b.pick.reach.at((200, 0), 40, way, OPEN)
    b.driver.go(b.pick.reach.route(b.driver.goal, q)[1:])
    b.run(12)
    b.driver.go([b.pick.reach.at((200, 0), -8, way, OPEN)], pick.SLOW)
    b.run(12)
    up = b.driver.guard(b.driver.angles)
    b.run(5)
    check(b.arm.hit == 0 and up > 4 and abs(b.driver.guard(b.driver.angles) - up) < 1 and "too close to the table" in " ".join(b.said + [b.driver.note, b.pick.note]),
          f"told to go through the table, it stops, and waits {up:.0f} mm above it")


def sticky():
    """Joints that stick more or less than usual mustn't feel like touching something."""
    for much in (0.05, 0.2, 0.5):
        b = Bench(sticky=much)
        b.ready()
        b.pick.start()
        b.run(150, lambda p: p.state != "working")
        check(b.pick.state == "ready", f"joints that stick by {much} N m: \"{b.pick.note}\"")


def pushed():
    """Something shoves the arm down on its way to the cube, or gets dragged along by it."""
    for newtons, seconds, at in ((40, 0.6, 38), (20, 0.4, 25), (40, 0.6, None)):       # None: at the bottom, where it waits
        b = Bench()
        b.ready()
        b.pick.start()
        gripper, since = b.arm.m.body("gripper_link").id, []

        def shove(p):
            d = p.driver
            if d.watch and d.route and not since and (d.speed == 0 if at is None else p.reach.tip_height(d.goal) - p.sag[2] < at):
                since.append(b.t)
            b.arm.d.xfrc_applied[gripper][2] = -newtons if since and b.t - since[0] < seconds else 0
            return p.state != "working"
        b.run(60, shove)
        b.arm.d.xfrc_applied[gripper][2] = 0
        b.run(3)
        up = b.driver.guard(b.driver.angles)
        check(since and up > 5, f"shoved down with {newtons} N at {at or 'the bottom, 9'} mm: it comes back up, {up:.0f} mm above the table")
        b.pick.go_back()
        check(b.run(60, lambda p: p.state == "ready"), "  and B still works")
    b = Bench()
    b.ready()
    swing = b.driver.goal.copy()
    swing[0] += np.radians(90) * (1 if swing[0] < 0 else -1)
    start = b.driver.angles[0]
    b.driver.go([swing], np.radians(60))
    b.run(0.5)
    b.arm.m.dof_damping[b.arm.m.joint(NAMES[0]).dofadr[0]] += 5
    b.run(12, lambda p: not b.driver.route)
    went = abs(np.degrees(b.driver.angles[0] - start))
    check("in the arm's way" in b.driver.note + b.pick.note and went < 60, f"pushing something along stops it too, after {went:.0f} deg")


def smooth():
    """Down to the cube in one move, without stopping on the way."""
    b = Bench()
    b.ready()
    b.pick.start()
    down = []

    def note(p):
        up = p.reach.tip_height(b.driver.angles)
        if up < 50:
            down.append((b.t, up))
        return up < 15
    b.run(60, note)
    t, up = np.array(down).T
    waits = max(t[k:][up[k:] < up[k] - 1][0] - t[k] for k in range(len(t)) if up[k] > 20)      # at the bottom it settles
    check(t[-1] - t[0] < 3 and waits < 0.5, f"from 50 mm down to 15 in {t[-1] - t[0]:.1f} s, never still for more than {waits:.1f} s")


def gentle():
    """It must hold the cube lightly, all the way, and never squeeze hard, not even for a moment."""
    for friction, mass in ((0.3, 0.010), (0.3, 0.020), (0.5, 0.010)):        # kg: printed at 20 % infill, solid
        b = Bench(friction=friction, mass=mass)
        b.ready()
        b.pick.start()
        b.run(60, lambda p: b.arm.m.actuator_forcerange[JAW, 1] < CLOSES * 0.0295)
        b.arm.squeezed = 0.0
        b.run(60, lambda p: p.doing.startswith("Carrying"))
        first, loads = b.arm.squeezed, []
        b.run(60, lambda p: loads.append(abs(b.driver.loads[JAW])) or p.doing.startswith("Setting"))
        check(b.pick.state == "working" and first <= CLOSES + 0.1,
              f"friction {friction}, {mass * 1000:.0f} g: grabs it with {first:.0f} % of the jaw's strength at most")
        check(loads and max(loads) < HOLDING + 0.1, f"  carries it with {np.median(loads):.0f} %, {max(loads or [0]):.0f} % at most")
        b.run(90, lambda p: p.state != "working")
        check(b.pick.state == "ready", f"  \"{b.pick.note}\"")
    b = Bench()
    b.ready()
    b.pick.start()
    b.run(60, lambda p: p.doing.startswith("Carrying"))
    b.arm.d.qpos[-7:-4] = 0.3, 0.3, 0.0126          # gone from between the fingers
    b.run(60, lambda p: p.state != "working")
    check("Dropped" in b.pick.note, f"it notices when the cube is gone: \"{b.pick.note}\"")
    b, pick.HELD = Bench(), np.radians([40, 50])        # as if the jaw's angle meant something else
    b.ready()
    b.pick.start()
    b.run(60, lambda p: p.state != "working")
    b.run(5, lambda p: False)
    pick.HELD = np.radians([14, 50])
    check("Holding something" in b.pick.note and b.driver.angles[JAW] < np.radians(32) and abs(b.driver.loads[JAW]) > 5,
          f"when it isn't sure, it doesn't let go: \"{b.pick.note}\"")
    b.pick.go_back()
    b.run(60, lambda p: p.state == "ready")
    check(b.pick.state == "ready" and b.driver.met is None and b.arm.cube[1] < 13.5, "  B lets go of it and goes back")
    by_eye = (  # (where the camera saw it, where the joints said it was): real tries, from before the new gripper
            ((207.9, 11.4), (213.3, 4.6)), ((199.8, -117.9), (195, -134.2)), ((180.8, 120.9), (186.4, 120.8)),
            ((240, -44.8), (243.6, -48.5)), ((200.8, 92.6), (201.3, 99)), ((256.1, -8.8), (255.8, -9)),
            ((151.8, -13.7), (162.8, -19.3)), ((159.1, -87.1), (162.5, -105.4)), ((167.8, -112.5), (171.5, -127.2)))
    with tempfile.TemporaryDirectory() as tmp:
        file = Path(tmp) / "aim.json"
        file.write_text(json.dumps(dict(tries=[dict(camera_mm=c, joints_say_mm=j) for c, j in by_eye])))
        aim = Aim(None, file)
    right, middle = aim.miss((180, -100)), aim.miss((195, 0))
    check(right[1] < -8 and abs(middle[1]) < 6, f"tries by eye count: on the right it aims {-right[1]:.0f} mm further right, "
                                                 f"in the middle {-middle[1]:.0f}")


def grabs():
    """The first grab, with nothing measured yet, from all over and turned every way."""
    ok, n, notes = 0, 0, []
    for cube, turn in (((195, 0), 0), ((180, 70), 0.6), ((220, -30), 1.1), ((175, -40), 0.8), ((230, 40), 0.2),
                       ((170, 110), 1.4)):
        b = Bench(cube, turn)
        b.ready()
        b.pick.start()
        b.run(120, lambda p: p.state != "working")
        n += 1
        ok += b.pick.state == "ready"
        if b.pick.state != "ready":
            notes.append((cube, turn, b.pick.note))
    check(ok == n, f"first grab works from {ok} of {n} places {notes or ''}")


def records():
    """Every grab leaves pictures and joint readings behind, and nothing is written in between."""
    with tempfile.TemporaryDirectory() as tmp:
        b, r, picture = Bench(), pick.Recorder(tmp), np.zeros((60, 40, 3), np.uint8)
        b.ready()
        r(b.t, picture, b.pick, None)
        check(not any(Path(tmp).iterdir()), "nothing is recorded before a grab")
        b.pick.start()
        b.run(20, lambda p: r(b.t, picture, p, None))
        b.pick.stop()
        b.run(3, lambda p: r(b.t, picture, p, None))
        here = next(p for p in Path(tmp).iterdir() if p.is_dir())
        rows = [json.loads(x) for x in (here / "joints.jsonl").read_text().splitlines()]
        n = len(list(here.glob("*.jpg")))
        check(r.file is None and n == len(rows) - 1 > 150 and rows[0]["start"]["cube_mm"],
              f"a grab is recorded, {n} pictures with the joints for each")


def stops():
    b = Bench()
    b.pick.start()
    check(b.pick.state == "ready", f"nothing starts before the cube is seen: \"{b.pick.note}\"")
    b.ready()
    b.pick.start()
    check(b.run(60, lambda p: p.doing.startswith("Carrying")), "it grabs it")
    b.run(2)
    b.pick.stop()
    at = b.driver.angles.copy()
    b.run(2)
    check(b.pick.state == "stopped" and np.abs(b.driver.angles - at)[:JAW].max() < 0.03, "Space stops it where it is")
    check(abs(b.driver.goal[JAW] - b.driver.angles[JAW]) < 0.05, "and it stops squeezing")
    b.pick.start()
    check(b.pick.state == "stopped", "it won't carry on until it has gone back")
    b.pick.go_back()
    check(b.run(60, lambda p: p.state == "ready") and np.abs(b.driver.angles - HOME)[:5].max() < 0.05, "B takes it back")

    b = Bench()
    b.ready()
    b.pick.start()
    b.run(60, lambda p: p.doing.startswith("Carrying"))
    b.arm.jammed = PAN, b.driver.angles[PAN]
    b.run(30, lambda p: p.state != "working")
    check(b.pick.state == "stopped" and "in the arm's way" in b.pick.note, f"a blocked arm stops: \"{b.pick.note}\"")

    b = Bench()
    b.ready()
    b.pick.start()
    b.run(90, lambda p: p.doing.startswith("Squeezing"))
    b.hidden = True
    b.run(120, lambda p: p.state != "working")
    check(b.pick.state == "stopped" and "can't see it" in b.pick.note and not b.pick.aim.tries, f"if the camera can't see it after: \"{b.pick.note}\"")


def plain():
    """G: grab it, set it down, and go back, without squeezing it again to measure."""
    b = Bench()
    b.ready()
    spot = b.pick._next_spot(b.arm.cube[0])
    b.pick.start(measure=False)
    said = []
    b.run(120, lambda p: said.append(p.doing) or p.state != "working")
    off = np.hypot(*(b.arm.cube[0] - spot))
    check(b.pick.state == "ready" and b.pick.note == "1 placed." and not b.pick.aim.tries, f'G: "{b.pick.note}" in {b.t:.0f} s')
    check(not any("measure" in s for s in said) and off < 5 and b.arm.cube[1] < 14, f"no second squeeze, and it's {off:.1f} mm from its spot")
    check(np.abs(b.driver.angles - HOME)[:5].max() < 0.05 and b.arm.hit == 0, "and it goes back, without touching the table")
    b.ready()
    b.pick.start(measure=False)
    b.run(120, lambda p: p.state != "working")
    check(b.pick.note == "2 placed.", f'and again: "{b.pick.note}"')


def flows():
    """With G it goes up, over and down again in one go, and leaves the same way."""
    b = Bench()
    b.ready()
    b.pick.put_at((160, 100))
    b.pick.start(measure=False)
    b.run(60, lambda p: p.doing.startswith("Carrying"))
    still, waits, speed = 0.0, {}, 0.0

    def note(p):
        nonlocal still, speed
        q = np.array([a for _, a in b.driver.past])
        speed = max(speed, b.driver.pace)
        still = still + DT if len(q) > 5 and np.ptp(q[-5:], axis=0).max() < np.radians(0.15) else 0.0
        waits[p.doing] = max(waits.get(p.doing, 0.0), still)
        return p.state != "working" or p.doing.startswith("Looking")
    b.run(60, note)
    check(b.pick.doing.startswith("Looking") and waits["Carrying it"] < 0.4 and waits["Going back"] < 0.4,
          f"never still for more than {max(waits['Carrying it'], waits['Going back']):.1f} s on the way there and back")
    check(b.driver.route and speed <= pick.CRUISE + 1e-6, f"it looks while it's still going back, at {np.degrees(speed):.0f} deg/s at most")
    b.run(60, lambda p: p.state != "working")
    check(b.pick.state == "ready" and b.arm.hit == 0 and b.arm.cube[1] < 14, f'"{b.pick.note}"')


def aims():
    """learn_aim.py's curve goes into the aim, and misses from before it don't count any more."""
    with tempfile.TemporaryDirectory() as tmp:
        curve, tries = Path(tmp) / "short.json", Path(tmp) / "placed.json"
        curve.write_text(json.dumps(dict(time="2026-12-27T21:00:00", seen_mm=[180, 220, 260], short_mm=[14, 6, 4])))
        tries.write_text(json.dumps(dict(tries=[dict(time="2026-12-25T21:00:00", camera_mm=[180, 0], arm_mm=[186, 9])])))
        aim = Aim(tries, short=curve)
        near, middle, far = (np.hypot(*(aim.miss(r * unit(0.5)))) for r in (150, 200, 300))
        check(abs(near - 14) < 0.1 and abs(middle - 10) < 0.1 and abs(far - 4) < 0.1, f"{near:.0f} mm further out up close, {middle:.0f}, and {far:.0f} far out")
        curve.write_text(json.dumps(dict(time="2026-12-27T21:00:00", seen_mm=[180, 220], short_mm=[10, 10], aside=[[-40, 20], [-4, 2]])))
        left = [aim_there.miss(200 * unit(np.radians(a))) @ unit(np.radians(a + 90)) for aim_there in [Aim(None, short=curve)] for a in (-60, -10, 40)]
        check(np.allclose(left, [-4, -1, 2], atol=0.01), f"and to the side by which way it is: {np.round(left, 1).tolist()} mm")
        aim.add(np.array([200.0, 0]), np.array([213.0, 0]))
        check(12 < aim.miss((200, 0))[0] < 13.1 and aim.miss((180, 0))[0] > 15, f"measured 3 mm more there: now {aim.miss((200, 0))[0]:.0f}")


def lets_go():
    """Letting go, it mustn't squeeze harder first, not even for a moment. And it doesn't creep if the jaw moved on meanwhile."""
    b = Bench()
    b.ready()
    b.pick.start(measure=False)
    b.run(60, lambda p: p.doing.startswith("Setting"))
    b.arm.squeezed = 0.0
    b.run(60, lambda p: b.driver.met is not None and p._calm(3))
    b.driver.grip(b.driver.met, HOLDING)
    held, capped, raised = b.driver.angles[JAW], b.arm.limit_jaw, []
    b.arm.limit_jaw = lambda percent: (raised.append((percent, np.degrees(b.driver.angles[JAW] - held))), capped(percent))
    b.run(60, lambda p: p.state != "working")
    check(raised and raised[0][0] == OPENS and raised[0][1] > 0.9, f"the jaw only gets more strength once it's opening: {raised[0][1]:.1f} deg")
    b.driver.grip(None, CLOSES)
    check(raised[-1][0] == CLOSES, "it gets less strength at once, before it closes")
    b = Bench()
    b.ready()
    start = b.driver.goal.copy()
    b.driver.goal = b.driver.goal + np.eye(6)[JAW] * np.radians(3)         # it opened 3 deg more while the move was worked out
    stops, was = start + np.outer(np.linspace(0, 1, 40)[1:], np.radians([20, 0, 0, 0, 0, 0])), b.t
    b.pick.state, b.pick.job = "working", b.pick._along([start + 1e-4, *stops], np.append(0.003, np.full(39, 0.5)))
    b.run(60, lambda p: p.state != "working")
    check(b.t - was < 2, f"a move that starts 3 deg from where the jaw is takes {b.t - was:.1f} s")


def clicks():
    """Click where it goes, then G."""
    b = Bench()
    b.ready()
    before = b.driver.goal.copy()
    b.pick.put_at((160, 100))
    b.run(1)
    check(b.pick.state == "ready" and np.allclose(b.driver.goal, before) and b.pick.target is not None, "a click only marks it")
    for at, word in (((330, 0), "Too far"), ((60, 40), "Too close"), ((-120, 150), "camera")):
        b.pick.put_at(at)
        check(b.pick.target is None and word in b.pick.note, f'{at}: "{b.pick.note}"')
    b.pick.put_at(b.pick.cube.centre + (2, 0))
    b.pick.start(measure=False)
    check(b.pick.state == "ready" and "already there" in b.pick.note, f'on the cube: "{b.pick.note}"')
    # What the aim test and the 8 spots taught it, as if this camera were off the same way everywhere
    know = [dict(camera_mm=wrong(np.array(s)).tolist(), arm_mm=list(s)) for s in SPOTS]
    for at in ((165, 95), (225, -60), (195, 25)):
        b = Bench()
        b.pick.aim.tries = list(know)
        b.ready()
        b.pick.put_at(at)
        check(b.pick.target is not None, f"{at} can be clicked")
        b.pick.start(measure=False)
        b.run(5)
        b.pick.put_at((150, 50))
        check(np.allclose(b.pick.target, at), "  a click while it's moving changes nothing")
        b.run(120, lambda p: p.state != "working")
        off = np.hypot(*(wrong(b.arm.cube[0]) - at))
        check(b.pick.state == "ready" and off < 6 and b.pick.target is None and "from where you clicked" in b.pick.note,
              f'  {off:.1f} mm off: "{b.pick.note}"')
        check(b.arm.hit == 0 and b.arm.cube[1] < 14, "  flat on the table, and no finger touched it")


def resting():
    """A rest position chosen with R: B goes there, and so does it after a grab."""
    aside = HOME.copy()
    aside[PAN] += np.radians(15)
    b = Bench()
    b.ready()
    b.pick.rest.pose = aside
    b.pick.go_back()
    check(b.run(40, lambda p: p.state == "ready") and np.abs(b.driver.angles - aside)[:5].max() < 0.05, "B goes to where it rests")
    b = Bench()
    b.ready()
    b.pick.rest.pose = aside
    b.pick.start()
    b.run(5)
    b.pick.stop()
    b.pick.choose_rest()
    check(b.driver.torque and "Press B" in b.pick.note, "R is refused until it has gone back")
    b.pick.go_back()
    check(b.run(60, lambda p: p.state == "ready") and np.abs(b.driver.angles - aside)[:5].max() < 0.05, "after a stop, B goes there too")
    b.pick.choose_rest()
    check(b.driver.torque and "Hold the arm" in b.pick.note, "then R warns before it goes limp")


def misses():
    b = Bench(sees=lambda xy: wrong(xy) + (0, 45))
    b.ready()
    b.pick.start()
    b.run(120, lambda p: p.state != "working")
    check(b.pick.state == "stopped" and "Missed" in b.pick.note, f"45 mm off: \"{b.pick.note}\"")
    check(b.driver.angles[JAW] > OPEN - 0.2 and b.pick.reach.tip(b.driver.angles)[0][2] > 45, "and it's back up, jaw open")
    b.pick.go_back()
    check(b.run(60, lambda p: p.state == "ready"), "B takes it back")
    # The fixed finger comes down right on the cube
    b = Bench(turn=0.0)
    b.ready()
    cube, way = b.pick.cube, b.pick._ways(b.pick.cube.centre, b.pick.cube.along, 12.0)[0]
    cube.centre = b.arm.cube[0] + 22 * np.array([np.cos(way), np.sin(way)]) - (5, 0)
    start = b.arm.cube[0]
    b.pick.start()
    b.run(120, lambda p: p.state != "working")
    check("touched something" in b.pick.note, f"landing on it: \"{b.pick.note}\"")
    check(np.hypot(*(b.arm.cube[0] - start)) < 25, f"without shoving it far ({np.hypot(*(b.arm.cube[0] - start)):.0f} mm)")


if __name__ == "__main__":
    parts = {f.__name__: f for f in (spots, low, high, near, over, table, sticky, smooth, pushed, gentle, grabs, records, stops, plain, flows, aims, lets_go, clicks, resting, misses)}
    for name in sys.argv[1:] or parts:
        print(name)
        parts[name]()
    print(f"\n{len(fails)} FAILED" if fails else "\nAll good.")
    sys.exit(1 if fails else 0)
