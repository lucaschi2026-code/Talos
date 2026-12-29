"""Plays the pushing game with the whole simulated arm: slide.py moves it, it hangs, sticks and trails like the real one, and the
block slides, turns and tips by MuJoCo's own physics.

    python rl/push_check.py --player rl/player.npz --games 40       # with the Python that cv/ uses, not the training one
    python rl/push_check.py --rule                                  # a simple hand-written player, to compare with
    python rl/push_check.py --random                                # an untrained one, only to see that it all runs

The player only gets what it will get for real: a picture 7 times a second that's up to 0.3 s old, the block's place only if enough of
it shows past the arm, a mm off, and an arm that lands a few mm from where the camera thinks. It must not touch the table, which may be
4 mm higher or lower than thought.
"""

import argparse
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "cv"), str(HERE.parent / "control")]
from player import Player  # noqa: E402
from reach import CantReach  # noqa: E402
from slide import EVERY, GAME, inside  # noqa: E402
from test_pick import DT, SimArm  # noqa: E402
from test_slide import LATE, REAL, Late, Track  # noqa: E402

SPOTS, TO, APART, HALF = (GAME[k] for k in ("SPOTS", "TO", "APART", "HALF"))
THERE, CAMERA, SPEED, STEPS = (GAME[k] for k in ("THERE", "CAMERA", "SPEED", "STEPS"))
SLIP = 0.15, 0.5                # friction of the block on the table, and against the fingers
TABLE = 4.0                     # mm: how far off the table's height may be
AIM, AIM_MOST = 0.003, 0.007    # m: how far the fingertips are from where the camera thinks: typical, and at most
PICTURES = 1 / 7                # s between two pictures
OLD = 0.10, 0.30                # s: how old one is when it's been worked out
ENOUGH = 0.5                    # share of the block that has to show
NOISE = np.array([0.001, 0.001, np.radians(2)])     # m, m, rad
MASS = 0.010, 0.017             # kg, a cube. A bar is twice that


# ---------------------------------------------------------------------- players

class Rule:
    """Goes round behind the block and pushes it to the spot, putting itself in line all the time. Same calls as player.Player."""
    ROUND, BESIDE = 0.048, 0.010        # m: how far from the block's middle it goes round, and how far off the line it may push from

    def start(self):
        self.guess, self.seen = None, None

    def __call__(self, tip, seen, told, goal, age, long):
        fresh = self.seen is None or np.any(seen != self.seen)
        if fresh:
            self.guess, self.seen = np.array(seen[:2]), np.array(seen)
        out = goal - self.guess
        far = np.hypot(*out)
        out = out / (far + 1e-9)
        c = abs(np.cos(seen[2]) * out[0] + np.sin(seen[2]) * out[1])
        half = HALF * (1 + (long - 1) * c) + 0.011              # from its middle to the fingertips' when they touch
        rel = tip - self.guess
        behind, side = -rel @ out, rel @ np.array([-out[1], out[0]])
        if abs(side) < 0.018 and 0 < behind < half:             # it can't be inside: it has pushed the block along since the picture
            self.guess = self.guess + out * (half - behind)
        if far < 0.004 or (far < THERE and behind < half + 0.004):
            go = -out * 0.3 if behind < half + 0.012 else np.zeros(2)       # there: back off a little, and wait
        elif behind > half - 0.012 and abs(side) < self.BESIDE:
            go = out * np.clip(far * 14, 0.25, 0.7) - np.array([-out[1], out[0]]) * np.clip(side * 90, -0.6, 0.6)
        else:                                                   # round it, the short way
            r = self.ROUND + (long - 1) * 0.010
            now, back = np.arctan2(rel[1], rel[0]), np.arctan2(-out[1], -out[0])
            turn = (back - now + np.pi) % (2 * np.pi) - np.pi
            for way in (turn, turn - np.sign(turn) * 2 * np.pi):            # or the long way, if that's outside where it may go
                a = now + np.clip(way, -0.5, 0.5)
                to = self.guess + r * np.array([np.cos(a), np.sin(a)])
                if np.hypot(*(inside(to) - to)) < 0.008:
                    break
            go = (to - tip) / (SPEED * 0.25)
        return np.clip(go, -1, 1)


class Random:
    """An untrained player: player.py with random weights."""
    def __new__(cls, seed=0):
        rng, p = np.random.default_rng(seed), Player.__new__(Player)
        sizes = [GAME["FRAMES"] * GAME["FRAME"] + GAME["STILL"], 64, 64, 2]
        p.layers = [(rng.normal(size=(a, b)) / a ** 0.5, np.zeros(b)) for a, b in zip(sizes, sizes[1:])]
        p.many = GAME["FRAMES"]
        p.start()
        return p


# ---------------------------------------------------------------------- the game

class Table:
    """The arm, the block and the phone."""

    def __init__(self, rng):
        self.rng, u = rng, rng.uniform
        self.long = int(rng.integers(1, 3))
        self.slip, self.grip, self.height = u(*SLIP), u(*SLIP), u(-TABLE, TABLE)
        self.off = np.clip(rng.normal(size=2) * AIM, -AIM_MOST, AIM_MOST)
        self.goal = self.spot()
        tries = np.array([self.spot() for _ in range(32)])
        far = np.hypot(*(tries - self.goal).T)
        self.block = tries[np.abs(np.clip(far, *APART) - far).argmin()]
        self.turn, mass = u(-np.pi, np.pi), u(*MASS) * self.long
        late = (LATE * u(0.8, 1.2) + u(-0.015, 0.015, 6)).view(Late)

        def more(spec):
            block = spec.body("cube").geoms[0]
            block.size, block.mass, block.conaffinity = [HALF * self.long, HALF, HALF], mass, 13        # and the fingers' real shape
            for g in spec.geoms:
                if g.contype in (4, 8):         # the fingers
                    g.friction, g.priority, g.solref, g.solimp = [self.grip, 0.005, 0.0001], 2, block.solref, block.solimp
        self.arm = SimArm(self.block * 1000, self.turn, self.height, friction=self.slip, creep=True, more=more, **dict(REAL, late=late))
        self.track = Track(self.arm)
        self.body = self.arm.m.body("cube").id
        self.camera = np.asarray(CAMERA, float) + u(-0.02, 0.02, 3)
        self.old, self.next, self.coming = u(OLD[0], OLD[1] - 0.05), 0.0, []
        self.seen, self.when = self._noisy(self.place()), 0.0           # it saw it well before the arm came
        self.shown = []

    def spot(self):
        r, w = self.rng.uniform(*SPOTS), self.rng.uniform(*TO)
        return r * np.array([np.cos(w), np.sin(w)])

    def place(self):
        """The block's x, y (m) and turn."""
        b = self.arm.d.body("cube")
        return np.array([*b.xpos[:2], np.arctan2(b.xmat[3], b.xmat[0])])

    def _noisy(self, at):
        return at + self.rng.normal(size=3) * NOISE

    def shows(self):
        """How much of the block the phone sees past the arm, 0 to 1: rays to its top and its edges."""
        b, m, d = self.arm.d.body("cube"), self.arm.m, self.arm.d
        x = np.linspace(-0.9, 0.9, 5)
        p = np.array([[i, j, 1.0] for i in x for j in x]) * HALF * [self.long, 1, 1]
        rays = p @ b.xmat.reshape(3, 3).T + b.xpos - self.camera
        hit, only = np.zeros(1, np.int32), np.array([1, 0, 0, 0, 0, 0], np.uint8)
        far = np.linalg.norm(rays, axis=1)
        free = [not 0 <= mujoco.mj_ray(m, d, self.camera, r / f, only, 1, self.body, hit) < f - 0.001 for r, f in zip(rays, far)]
        return float(np.mean(free))

    def look(self, now):
        """The phone: takes pictures, and hands over the ones that are ready."""
        while now >= self.next:
            share = self.shows()
            self.shown.append(share >= ENOUGH)
            self.coming.append((now + self.old + self.rng.uniform(0, 0.05), now, self._noisy(self.place()) if share >= ENOUGH else None))
            self.next += PICTURES
        while self.coming and self.coming[0][0] <= now:
            _, taken, at = self.coming.pop(0)
            if at is not None:
                self.seen, self.when = at, taken


def play(case):
    seed, kind = case
    rng = np.random.default_rng(seed)
    t = Table(rng)
    b, s, off = t.track, t.track.slide, t.off
    player = Rule() if kind == "rule" else Random() if kind == "random" else Player(kind)
    player.start()
    out = dict(seed=seed, long=t.long, slip=t.slip, grip=t.grip, table=t.height, apart=np.hypot(*(t.block - t.goal)) * 1000)
    s.place_blocks([(("cube", "bar")[t.long - 1], (t.seen[:2] + off) * 1000, t.seen[2])])
    try:
        s.begin(s.beside(t.seen[:2] + off, t.goal + off, t.long))
    except CantReach as e:
        s.note, s.state = str(e), "stopped"
    b.until(lambda: s.sliding or s.state != "working")
    out.update(down=b.t, bumped=np.hypot(*(t.place()[:2] - t.block)) * 1000)       # mm: how far coming down moved the block
    began, told, far, lags, high = b.t, s.at / 1000 - off, [], [], []
    t.next = b.t
    for _ in range(int(STEPS)):
        if not s.sliding:
            break
        t.look(b.t)
        action = player(s.tip() - off, t.seen, told, t.goal, b.t - t.when, t.long)
        told = s.to(inside(told + np.clip(action, -1, 1) * SPEED * EVERY) + off) - off
        for _ in range(round(EVERY / DT)):
            b.step()
            high.append(b.arm.d.site("tip").xpos[2] * 1000 - 10)
        far.append(np.hypot(*(t.place()[:2] - t.goal)) * 1000)
    out.update(stopped="" if s.sliding else s.note or "stopped", played=b.t - began)
    if s.sliding:
        s.finish()
        b.until(lambda: s.state != "working")
        if s.state != "ready":
            out["stopped"] = "going up: " + s.note
    at = t.place()
    left = np.array(far or [np.hypot(*(at[:2] - t.goal)) * 1000]) > THERE * 1000
    after = EVERY * (len(left) - np.argmax(left[::-1])) if left.any() else 0.0
    up = b.arm.d.body("cube").xpos[2] * 1000 - t.height - HALF * 1000       # mm: more than 0 if it fell over or lies on something
    out.update(far=np.hypot(*(at[:2] - t.goal)) * 1000, hit=b.arm.hit, shown=np.mean(t.shown) if t.shown else 1.0,
               high=(min(high, default=0), max(high, default=0)), lost=not in_reach(at[:2]) or abs(up) > 4)
    out["there"] = out["far"] < THERE * 1000
    out["seconds"] = after if out["there"] else out["played"]
    return out


def in_reach(xy):
    """Can the arm still get at a block there?"""
    return np.hypot(*(inside(xy) - xy)) < 0.012


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--player", default=str(HERE / "player.npz"))
    ap.add_argument("--rule", action="store_true")
    ap.add_argument("--random", action="store_true")
    ap.add_argument("--games", type=int, default=24)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--cores", type=int, default=4)
    args = ap.parse_args()
    kind = "rule" if args.rule else "random" if args.random else args.player
    if kind == args.player and not Path(kind).exists():
        sys.exit(f"There's no trained player at {kind} yet. --rule plays with a simple hand-written one.")
    start, games = time.time(), []
    with Pool(min(4, max(1, args.cores))) as pool:
        for g in pool.imap(play, [(args.seed + i, kind) for i in range(args.games)]):
            games.append(g)
            how = "THERE" if g["there"] else "LOST " if g["lost"] else "no   "
            print(f"game {g['seed']:3d} {('cube', 'bar ')[g['long'] - 1]} from {g['apart']:3.0f} mm, slip {g['slip']:.2f} {g['grip']:.2f}, "
                  f"table {g['table']:+.1f}: {how} {g['far']:5.1f} mm off, {g['seconds']:4.1f} s, saw it {100 * g['shown']:3.0f} %, "
                  f"height {g['high'][0]:+.1f} to {g['high'][1]:+.1f}, table touched with {g['hit']:.1f} N"
                  + (f", bumped it {g['bumped']:.0f} mm coming down" if g["bumped"] > 1 else "")
                  + (f", STOPPED: {g['stopped']}" if g["stopped"] else ""), flush=True)
    n, far, there = len(games), np.array([g["far"] for g in games]), [g for g in games if g["there"]]
    touched, stopped = [g["hit"] for g in games if g["hit"] > 0], [g for g in games if g["stopped"]]
    took, down = np.median([g["seconds"] for g in there]) if there else 0, np.median([g["down"] for g in games])
    print(f"\n{n} games: {len(there)} ({100 * len(there) / n:.0f} %) within {THERE * 1000:.0f} mm at the end, half of them within "
          f"{np.median(far):.0f} mm, {sum(g['lost'] for g in games)} lost. {took:.1f} s to get there, and {down:.1f} s to come down first. "
          f"Touched the table in {len(touched)} (at most {max(touched, default=0):.1f} N), stopped in {len(stopped)}. "
          f"The phone saw the block {100 * np.mean([g['shown'] for g in games]):.0f} % of the time. {time.time() - start:.0f} s")


if __name__ == "__main__":
    main()
