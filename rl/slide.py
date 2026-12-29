"""Slides the closed fingertips over the table: turns the places the player wants them, ten times a second, into joints.

    driver = SlideDriver(arm)                       # instead of aim_test.py's Driver: it can also follow a moving place
    s = Slide(driver, reach, table)                 # a Pick, so it has its keys, notes and stops: tick() it 50 times a second
    s.place_blocks([("cube", (190, -20), 0.3)])     # mm, so it comes down beside them
    s.begin(s.beside(block, goal, long))            # m. Comes down there. s.sliding is True once it's down
    told = s.to((x, y))                             # m, ten times a second. Returns where it's really told to go
    s.tip()                                         # m: where the joints say the fingertips are
    s.finish()                                      # up again, and back to where it rests

The wrist roll stays at 0 and the tip point HEIGHT above the table: the finger's lowest edge is 2 mm below that. Straight down as far
as it could, the elbow would have to turn 110 deg/s to slide out at 80 mm/s, 230 mm away. So it leans out a little earlier than it has
to, more and more. That's never more than 45 deg/s, and there's no sudden start. slide.py never talks to the arm itself.

It stops by itself, with why in `note`: too close to the table (the driver's guard: then it goes up), a joint that stays behind (the
driver too), fingertips that stay behind or can't get down.
"""

import ast
import sys
from collections import deque
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cv"))
sys.path.insert(0, str(HERE.parent / "control"))
from aim_test import BACK_UP, CLEAR, SPEED as GENTLE, TOO_LOW, Driver  # noqa: E402
from pick import HOVER, STEP, Pick, Trouble  # noqa: E402
from reach import ELBOW, FLEX, INSIDE, JAW, PAN, SHOULDER, CantReach  # noqa: E402


def game_numbers():
    """The numbers at the top of push_env.py (SPEED, REACH, ...). Reads them as text, as there's no JAX next to the arm."""
    names = {"jp": np}
    for line in ast.parse((HERE / "push_env.py").read_text(encoding="utf8")).body:
        if isinstance(line, ast.Assign):
            try:
                exec(compile(ast.Module([line], []), "push_env.py", "exec"), names)
            except Exception:           # that one needs JAX
                pass
    return names


GAME = game_numbers()
EVERY, REACH, WAYS = GAME["DT"], GAME["REACH"], GAME["WAYS"]        # s between two places, m, rad
HEIGHT = 10.0                   # mm: the tip point above the table
FASTEST = np.radians(45)        # rad/s: no joint goes faster
LEAN, LEAN_FROM, LEAN_TO, BEND = np.radians(25), 155.0, 305.0, 1.3   # it leans 0 at LEAN_FROM mm out, to LEAN at LEAN_TO, along this power
LEANS_HIGH = 32                 # deg: it may lean this much on the way down, which only takes more than LEAN high up and far out
WAIT = np.array([0.0, 0.005, 0.022, 0.047, 0.0, 0.0])    # s: how much later each joint is told. The shoulder trails that much more than the
                                # wrist, by the recordings of 2026-12-27 and 28: told at once, sliding out would dip the fingertips
DOWN, UP = 1.5, 5.0             # 1/s: how quickly it goes down when it's too high, and up when it's too low
NEARLY = 0.4                    # mm: fine
MORE = 5.0                      # mm: it never goes this much further down than what it needed where it came down
HIGH, HIGH_FOR = 4.0, 0.4       # mm, s: this much too high for this long, it's on top of something
BEHIND, MOVING, BEHIND_FOR = 9.0, 2.0, 0.25     # mm, mm, s: this far from wherever it was told to be lately, and moved less than that
LATELY = 0.35                   # s: the fingertips are at most this late
AROUND = (0.050, 0.065, 0.080)  # m from a block's middle to where it may come down beside it


def inside(xy):
    """The nearest place where the fingertips may go, m. Like push_env.inside."""
    r, w = np.clip(np.hypot(*xy), *REACH), np.clip(np.arctan2(xy[1], xy[0]), *WAYS)
    return np.array([r * np.cos(w), r * np.sin(w)])


class SlideDriver(Driver):
    """A Driver that can follow a place that keeps moving, with the same guard and stops."""
    follow = lift = None            # follow(s): the next goal, that much later. lift(): poses straight up from here

    def _next_goal(self, dt, ease):
        return (self.follow(dt * ease), 0) if self.follow else super()._next_goal(dt, ease)

    def _halt(self, note):
        self.follow = self.watch = None
        super()._halt(note)

    def go(self, *args, **more):
        with self.lock:
            self.follow = None
            super().go(*args, **more)

    def _back_up(self):
        if not self.follow:
            super()._back_up()
            return
        up, self.follow, self.watch = self.lift(), None, None       # the way it came would be back along the table
        self.trail.clear()
        self._set(up)
        self.speed, self.behind, self.note = GENTLE, 0.0, TOO_LOW


class Slide(Pick):
    def __init__(self, driver, reach, table=lambda xy: 0.0, rest=None):
        """driver: a SlideDriver. reach: a Reach with the real limits. table: its height as f(xy), or why that isn't known."""
        super().__init__(driver, reach, None, table, rest)
        self.sliding, self.enough = False, False
        self.at = self.want = np.zeros(2)       # mm: where the fingertips are told to be right now, and at the end of this 0.1 s
        self.left = 0.0                         # s until then
        self.lag = np.zeros(2)                  # mm: how much further out, and left, it's told to go for its sag
        self.up = self.up0 = 0.0                # mm: how much higher it's told to be, and when it had just come down
        self.trace, self.high, self.stuck = deque(), 0.0, 0.0
        self.plan, self.clock = deque(), 0.0    # (when, joints), s and rad: lately
        self.most = 0.0                         # rad/s: the fastest any joint was told to go

    # ------------------------------------------------------------------ the arm's shape

    @staticmethod
    def leans(r):
        """How far it leans out there, rad. r: mm."""
        return LEAN * np.clip((r - LEAN_FROM) / (LEAN_TO - LEAN_FROM), 0, 1) ** BEND

    def _solve(self, xy, height):
        """Joints with the fingertips there, mm. None if it can't. Quick and touches nothing shared: for the driver's thread."""
        r = np.hypot(*xy)
        lift = self.reach._joints(r / 1000, height / 1000, self.leans(r))
        if lift is None:
            return None
        q = np.array([np.arctan2(xy[1], xy[0]), *lift, 0.0, 0.0])
        fine = (q > self.reach.low + INSIDE)[:JAW].all() and (q < self.reach.high - INSIDE)[:JAW].all()
        return q if fine else None

    def _where(self, q):
        """The fingertips: x, y, up, mm."""
        a, b, c = q[SHOULDER], q[SHOULDER] + q[ELBOW], q[SHOULDER] + q[ELBOW] + q[FLEX]
        r, lengths = self.reach, np.array([self.reach.L1, self.reach.L2, self.reach.D]) * 1000
        out, up = lengths @ np.sin([a, b, c]), r.H * 1000 + lengths @ np.cos([a, b, c])
        return np.array([out * np.cos(q[PAN]), out * np.sin(q[PAN]), up])

    def _pose(self, xy, height, opens=None, jaw=0.0):
        """For the way down and up: like Pick's, with the roll at 0 and leaning as it will down there."""
        at = np.asarray(xy, float)[:2] + self.sag[:2]
        most, self.reach.least, self.reach.lean = self.reach.lean, np.degrees(self.leans(np.hypot(*at))), LEANS_HIGH
        try:
            return self.reach.at(at, self.table(xy) + height + self.sag[2], np.arctan2(at[1], at[0]) + self.reach.open0, jaw)
        finally:
            self.reach.least, self.reach.lean = 0, most

    # ------------------------------------------------------------------ coming down and going up

    def place_blocks(self, blocks):
        """What's on the table: (kind, middle, along) for each, kind "cube" or "bar", mm and rad."""
        self.reach.place_thing((5000, 5000), 0)
        self.reach.place_others([(kind, at, along, self.table(at)) for kind, at, along in blocks])

    def _clear(self, xy):
        """Can it come down there without touching anything?"""
        try:
            return self.reach.blocked([self._pose(xy, h) for h in (HOVER, HOVER / 2, HEIGHT)]) is None
        except CantReach:
            return False

    def beside(self, block, goal, long=1):
        """A good place to come down beside a block, m: behind it if it can, so it can push right away. After place_blocks."""
        block, goal = np.asarray(block, float)[:2], np.asarray(goal, float)
        back, ways = np.arctan2(*(block - goal)[::-1]), []
        for far in AROUND:
            for turn in np.radians(np.arange(-180, 180, 15)):
                at = block + (far + (long - 1) * 0.010) * np.array([np.cos(back + turn), np.sin(back + turn)])
                if np.hypot(*(inside(at) - at)) < 1e-6:
                    ways.append((abs(turn) + 5 * (far - AROUND[0]), tuple(at)))
        for _, at in sorted(ways):
            if self._clear(np.array(at) * 1000):
                return np.array(at)
        raise CantReach("There's no room for the fingers beside the block.")

    def begin(self, xy):
        """Come down there (m), and wait for places to go. After place_blocks."""
        if not callable(self.table):
            self.note = self.table
        elif not self.driver.torque:
            self.note = "Turn the motors on first (T)."
        elif self.state != "ready":
            self.note = "Press B to go back first."
        else:
            self.home = self.driver.goal.copy() if self.rest.pose is None else self.rest.pose.copy()
            self.sag, self.sliding, self.enough, self.floor = np.zeros(3), False, False, 0.0
            self.state, self.job, self.note = "working", self._slide(inside(xy) * 1000), ""

    def finish(self):
        """Up, and back to where it rests."""
        self.enough = True

    def stop(self, note="Stopped: holding here."):
        self.sliding = False
        super().stop(note)

    def tick(self):
        super().tick()
        if self.state != "working":
            self.sliding = False

    def _slide(self, xy):
        self.doing = "Coming down beside the block"
        if not self._clear(xy):
            raise Trouble("There's no room for the fingers there.")
        yield from self._hover(xy, None, 0.0)
        if (yield from self._down(xy, None, 0.0, HEIGHT))[1]:
            raise Trouble("Touched something on the way down.")
        self._start(xy)
        self.doing = "Pushing"
        while not self.enough:
            yield
        self.doing = "Going up"
        with self.driver.lock:
            self.sliding, self.driver.follow, self.driver.watch, self.driver.route = False, None, None, []
            at = self.at.copy()
            self.sag = np.append(self._turned(self.lag, at), self.up)
        yield from self._up(at, None, 0.0, HEIGHT)
        yield from self._home()

    def _lifted(self):
        """Poses straight up from here, for the driver when it's too low."""
        steps = np.arange(STEP, BACK_UP + STEP, STEP)
        ways = [self._solve(self._told(self.at), self.table(self.at) + HEIGHT + self.up + h) for h in steps]
        return [q for q in ways if q is not None] or [self.driver.goal.copy()]

    # ------------------------------------------------------------------ sliding

    @staticmethod
    def _turned(lag, xy):
        """(out, left) there as (x, y)."""
        c, s = xy / np.hypot(*xy)
        return np.array([c * lag[0] - s * lag[1], s * lag[0] + c * lag[1]])

    def _told(self, xy):
        return xy + self._turned(self.lag, xy)

    def _start(self, xy):
        with self.driver.lock:
            c, s = xy / np.hypot(*xy)
            self.lag = np.array([c * self.sag[0] + s * self.sag[1], c * self.sag[1] - s * self.sag[0]])
            self.up = self.up0 = self.sag[2]
            self.at, self.want, self.left = xy.copy(), xy.copy(), 0.0
            self.trace, self.high, self.stuck, self.most = deque(), 0.0, 0.0, 0.0
            self.plan, self.clock = deque([(0.0, self.driver.goal.copy())]), 0.0
            self.driver.go([self.driver.goal], watch=self._watch)
            self.driver.follow, self.driver.lift = self._follow, self._lifted
            self.sliding = True

    def tip(self):
        """Where the joints say the fingertips are, m."""
        return self._where(self.driver.angles)[:2] / 1000

    def to(self, xy):
        """Be there 0.1 s from now, or as close as the fastest joint gets by then. Returns where that is, m."""
        with self.driver.lock:
            want = inside(xy) * 1000
            if not self.sliding:
                return self.at / 1000
            now = self._solve(self._told(self.at), self._height(self.at))
            for _ in range(3):
                then = self._solve(self._told(want), self._height(want))
                if then is None or now is None:
                    want = self.at.copy()
                    break
                over = np.abs(then - now).max() / (FASTEST * EVERY)
                if over <= 1:
                    break
                want = self.at + (want - self.at) * 0.99 / over
            self.want, self.left = want, EVERY
            return want / 1000

    def _height(self, xy):
        return self.table(xy) + HEIGHT + self.up

    def _follow(self, dt):
        """The driver's next goal: a bit further towards the place it's told, and at the right height."""
        k = 1.0 if self.left <= dt else dt / self.left
        at = self.at + (self.want - self.at) * k
        q, was = self._solve(self._told(at), self._height(at)), self.plan[-1][1]
        if q is None:
            return self.driver.goal
        step = np.abs(q - was).max()
        if step > FASTEST * dt * 1.001:         # only right after it came down, or with the height changing on the way
            k *= FASTEST * dt / step
            at = self.at + (self.want - self.at) * k
            q = was + (q - was) * FASTEST * dt / step
        self.at, self.left = at, max(0.0, self.left - dt)
        if dt > 1e-6:
            self.most = max(self.most, np.abs(q - was).max() / dt)
        self.clock += dt
        self.plan.append((self.clock, q))
        while len(self.plan) > 2 and self.plan[1][0] < self.clock - WAIT.max():
            self.plan.popleft()
        when, plan = zip(*self.plan)
        return np.array([np.interp(self.clock - wait, when, joint) for wait, joint in zip(WAIT, np.array(plan).T)])

    def _watch(self, q, goal):
        """In the driver's thread, at every reading: puts the height right, and notices when it can't move."""
        d, tip = self.driver, self._where(q)
        now = d.past[-1][0]
        dt = min(now - self.trace[-1][0], 0.05) if self.trace else 0.0
        self.trace.append((now, self.at.copy(), tip[:2]))
        while self.trace[0][0] < now - LATELY:
            self.trace.popleft()
        low = self.table(tip[:2]) + HEIGHT - tip[2]
        if abs(low) > NEARLY:
            self.up = min(self.up + (UP if low > 0 else DOWN) * low * dt, self.sag_most)
            self.up = max(self.up, self.up0 - MORE)
        self.high = self.high + dt if low < -HIGH else 0.0
        away = np.hypot(*(np.array([at for _, at, _ in self.trace]) - tip[:2]).T).min()
        before = next(p for t, _, p in self.trace if t >= now - LATELY / 2)
        self.stuck = self.stuck + dt if away > BEHIND and np.hypot(*(tip[:2] - before)) < MOVING else 0.0
        if d.guard and d.guard(q) < CLEAR:
            d._back_up()            # the driver itself only looks when it's told to go down
        elif self.high > HIGH_FOR:
            d._halt("Stopped: the fingers are on top of something.")
        elif self.stuck > BEHIND_FOR:
            d._halt("Stopped: something is in the fingers' way.")
        else:
            return None
        return d.goal
