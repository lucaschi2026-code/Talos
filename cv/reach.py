"""Where the joints must go to put the fingertips over a spot, and a clear way to get there.

Works in the arm's frame like the rest of cv/: mm, x forward, y left, z up from the table. The arm's
shapes come from the sim model, with two things added that it mustn't touch: a box over the object
and the phone with the pole it stands on. For sort_blocks.py there's also the box
to drop things in, the other blocks on the table, and the block in the jaw. Never talks to the arm.

The gripper points as straight down as it can. The wrist flex stops at 93 deg, so more than about
50 mm up, or far out, it has to lean outwards a little; `over` uses the least lean that works.
"""

import sys
import threading
from itertools import permutations
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "control"))
from joints import NAMES, SIM_MODEL  # noqa: E402

PAN, SHOULDER, ELBOW, FLEX, ROLL, JAW = range(6)
UP = {SHOULDER: np.radians(-50), ELBOW: np.radians(80), FLEX: np.radians(60)}   # gripper level, 300 mm up
CREEPER_BOX = (50, 26, 45)      # mm: half length, half width, height. It's 85 x 35 x 35, so 7 to 10 mm spare
CUBE_BOX = (20, 20, 28)         # mm: the 25 mm cube with 7 mm spare round it and 3 above
PHONE_BOX = (100, 100, 60)      # mm: half x, half y, half height. The phone hangs over the table, 560 mm up: below it
                                # there's only air
OTHERS = {"cube": (17, 17, 28), "bar": (30, 17, 28), "standing bar": (17, 17, 53)}  # mm, like CUBE_BOX: blocks to stay off, 4.5 mm spare round them
HELD = {"cube": (14, 14.5, 14), "bar": (14, 27, 14), "standing bar": (27, 14.5, 14)}   # mm: half height, half length,
                                # half width of what's in the jaw
HELD_DOWN = {"standing bar": 12.5}      # mm: how far its middle is below the fingertips. It's held near its top
HELD_AT = 12.0                  # mm from the fixed finger's side of the fingertips to its middle
MOST = {"cube": 8, "bar": 4, "standing bar": 4}    # blocks it can keep off at once
POLE_BOX = (70, 60, 700)        # mm, the same: the tripod's pole, which stands beyond the phone, off the table's edge
POLE_BACK = 170                 # mm: how far beyond, from the picture of 2026-12-25
SAMPLE = np.radians(1.5)        # a path is checked every time a joint has moved this far
INSIDE = np.radians(1)          # stay this far inside the joint limits
TOUCHING = 1e-4                 # m
BENT = np.radians(15)           # the elbow stays at least this much bent if it can. Straighter than that, it and the shoulder
                                # have to swing 3 deg for every mm the fingertips go up or down
MAX_LEAN = 25                   # deg off straight down, unless told otherwise
ROUGHLY = np.radians(5)         # how far off a quick guess of the joints may be
STRETCHED = 0.98                # cosine of the elbow: closer to straight, or folded, than this it's too touchy to guess
LATE = 0.15                     # s: how much further the lifting joints may trail behind than the turning ones, or the other way
                                # round. In the recordings the pan is 0.09 to 0.13 late, and the shoulder up to 0.2 going up


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class CantReach(Exception):
    """The message says why, for the screen."""


class Reach:
    def __init__(self, low=None, high=None, path=SIM_MODEL, thing="creeper", box=CREEPER_BOX, tray=None, lean=MAX_LEAN,
                 lid=None):
        """low, high: the real servos' limits in rad, if they're tighter than the sim's. thing: what's on the table.
        tray: (half length, half width, height) of the box to drop things in, mm, if there is one. lid: its open lid, as in
        Tray.slab.
        lean: how far the gripper may lean outwards, deg."""
        self.thing, self.lean, self.least = thing, lean, 0      # least: deg it leans at least, for a better grip
        spec = mujoco.MjSpec.from_file(str(path))
        a, b, h = box
        for name, z, parts in ((thing, h / 2, [((a, b, h / 2), 0)]),
                               ("phone", 0, [(PHONE_BOX, 0), (POLE_BOX, POLE_BACK)])):
            body = spec.worldbody.add_body(name=name, mocap=True, pos=[5, 5, z / 1000])
            for half, back in parts:
                body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[v / 1000 for v in half], pos=[0, back / 1000, 0],
                              contype=0, conaffinity=25)    # touches the arm (1), the gripper (8), what it holds (16)
        around = [(f"{kind} {i}", OTHERS[kind]) for kind in OTHERS for i in range(MOST[kind])]
        for name, (a, b, h) in around + ([("box", tray)] if tray else []):
            body = spec.worldbody.add_body(name=name, mocap=True, pos=[5, 5, h / 2000])
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[a / 1000, b / 1000, h / 2000], contype=0, conaffinity=25)
            if name == "box" and lid:
                at, half, (out, steep) = lid
                (co, so), (cs, ss) = ((np.cos(v / 2), np.sin(v / 2)) for v in (out, -steep))       # up from level, then round
                body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[v / 1000 for v in half], contype=0, conaffinity=25,
                              pos=[at[0] / 1000, at[1] / 1000, (at[2] - h / 2) / 1000], quat=[co * cs, -so * ss, co * ss, so * cs])
        gripper = spec.body("gripper_link")
        tip = spec.site("tip").pos
        for kind, half in HELD.items():
            gripper.add_geom(name=f"held {kind}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[v / 1000 for v in half],
                             pos=[tip[0] + HELD_DOWN.get(kind, 0) / 1000, 0, tip[2] + HELD_AT / 1000], contype=16, conaffinity=0, mass=0)
        self.names = {name: "another block" for name, _ in around} | {thing: thing, "phone": "phone", "box": "box"}
        self.m = spec.compile()
        self.d, self.d2 = mujoco.MjData(self.m), mujoco.MjData(self.m)
        self.asking = threading.Lock()      # d2 answers one at a time
        self.adr = [self.m.joint(n).qposadr[0] for n in NAMES]
        limits = np.array([self.m.jnt_range[self.m.joint(n).id] for n in NAMES])
        self.low = np.maximum(limits[:, 0], limits[:, 0] if low is None else low)
        self.high = np.minimum(limits[:, 1], limits[:, 1] if high is None else high)
        self.tip_at, self.turned = self.d.site_xpos[self.m.site("tip").id], self.d.xmat[self.m.body("gripper_link").id]
        self.hold(None)
        self._pose(np.zeros(6))
        self.H = self.d.body("upper_arm_link").xpos[2]
        self.L1, self.L2 = self.m.body("forearm_link").pos[0], self.m.body("wrist_link").pos[0]
        self.D = self.m.body("gripper_link").pos[0] + self.m.site("tip").pos[0]
        a, b = (self._opens(np.array([0, *self._joints(0.17, 0.03, 0.0), roll, 0])) for roll in (0.0, 0.3))
        self.open0, self.roll_sign = a, np.sign(wrap(b - a))

    # ------------------------------------------------------------------ the arm's shape

    def _pose(self, q):
        self.d.qpos[self.adr] = q
        mujoco.mj_kinematics(self.m, self.d)

    def _opens(self, q):
        """Which way the jaw opens, seen from above: rad from forward towards left."""
        self._pose(q)
        return np.arctan2(self.turned[5], self.turned[2])

    def tip_height(self, q):
        """Only its height, mm. With its own copy of the arm, so any thread can ask while others use the rest."""
        with self.asking:
            self.d2.qpos[self.adr] = q
            mujoco.mj_kinematics(self.m, self.d2)
            return float(self.d2.site("tip").xpos[2]) * 1000

    def tip(self, q):
        """(middle of the closed fingertips, mm; which way the jaw opens, rad; lean off straight down, deg)."""
        opens = self._opens(q)
        return self.tip_at * 1000, opens, np.degrees(np.arccos(np.clip(-self.turned[6], -1, 1)))

    def _joints(self, r, z, lean):
        """Shoulder, elbow, wrist flex with the fingertips at radius r, height z (m), leaning out by `lean` rad."""
        r, wz = r - self.D * np.sin(lean), z + self.D * np.cos(lean) - self.H
        c = (r * r + wz * wz - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)
        if abs(c) > 1:
            return None
        elbow = np.arccos(c)
        shoulder = np.arctan2(r, wz) - np.arctan2(self.L2 * np.sin(elbow), self.L1 + self.L2 * np.cos(elbow))
        return shoulder, elbow, np.pi - lean - shoulder - elbow

    def _aimed(self, want, along, side, lean, jaw):
        aim = want.copy()
        for k in range(4):              # the fingertips may sit a little off the arm's centre line
            pan, r = np.arctan2(aim[1], aim[0]), np.hypot(*aim[:2])
            arm = self._joints(r, aim[2], lean)
            if arm is None:
                return None
            roll = self.roll_sign * wrap(along + side - pan - self.open0)
            q = np.array([pan, *arm, roll, jaw])
            if k < 3:
                self._pose(q)
                aim = aim + want - self.tip_at
        return q

    def _quick(self, want, opens, leans, low):
        """From one quick guess for all these leans at once: (the ones that aren't clearly past a joint's limit, or this
        lowest one, and the ones where it's near enough at all)."""
        pan, r = np.arctan2(want[1], want[0]), np.hypot(*want[:2]) - self.D * np.sin(leans)
        wz = want[2] + self.D * np.cos(leans) - self.H
        c = (r * r + wz * wz - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)
        elbow = np.arccos(np.clip(c, -1, 1))
        shoulder = np.arctan2(r, wz) - np.arctan2(self.L2 * np.sin(elbow), self.L1 + self.L2 * np.cos(elbow))
        same, roll = np.ones(len(leans)), self.roll_sign * wrap(opens - pan - self.open0)
        q = np.column_stack([pan * same, shoulder, elbow, np.pi - leans - shoulder - elbow, roll * same])
        fits = ((q > low - ROUGHLY) & (q < self.high[:JAW] + ROUGHLY)).all(axis=1)
        near = np.abs(c) < 1 + 1e-9
        return leans[near & (fits | (np.abs(c) > STRETCHED))], leans[near]

    def _past(self, q):
        """Names of the joints that would be past their limits, or too close to them."""
        return [n for n, v, a, b in zip(NAMES[:JAW], q, self.low, self.high) if not a + INSIDE < v < b - INSIDE]

    def over(self, xy, height, along, jaw=0.0):
        """Joint angles with the fingertips `height` mm above the table over xy, closing across `along`."""
        want, out = np.array([*xy, height]) / 1000, None
        for lean in np.radians(np.arange(0, self.lean + 1)):
            both = [self._aimed(want, along, side, lean, jaw) for side in (np.pi / 2, -np.pi / 2)]
            if both[0] is None:
                continue
            q = min(both, key=lambda q: abs(q[ROLL]))       # either finger may go on either side
            out = self._past(q)
            if not out:
                return q
        self._refuse(xy, out)

    def at(self, xy, height, opens, jaw=0.0):
        """The same, but with the jaw opening towards `opens` (rad), so the fixed finger is on the other side."""
        want, out, leans = np.array([*xy, height]) / 1000, None, np.radians(np.arange(self.least, self.lean + 1))
        low, high = self.low[:JAW] + INSIDE, self.high[:JAW] - INSIDE
        bent = np.maximum(low, [-9, -9, BENT, -9, -9])

        def past(q):
            """How far past the limits, rad. Below 0: it's fine."""
            return None if q is None else max((q[:JAW] - high).max(), (bent - q[:JAW]).max())

        likely, near = self._quick(want, opens, leans, bent)
        for lean in likely:
            q = self._aimed(want, opens, 0.0, lean, jaw)
            over = past(q)
            if over is not None and over < 0:
                break
        else:
            for lean in self._quick(want, opens, leans, low)[0]:        # only with the elbow straighter, then
                q = self._aimed(want, opens, 0.0, lean, jaw)
                if q is not None and not self._past(q):
                    return q
            for lean in near[::-1]:         # none: say what's in the way when it leans the most
                q = self._aimed(want, opens, 0.0, lean, jaw)
                if q is not None:
                    out = self._past(q)
                    if not out:
                        return q
                    break
            self._refuse(xy, out)
        # Whole degrees would make the arm swing back and forth on the way up or down: find the least lean that just works
        less = lean - np.radians(1)
        before = past(self._aimed(want, opens, 0.0, less, jaw)) if lean > leans[0] else None
        for _ in range(3 if lean > leans[0] else 0):
            k = 0.5 if before is None else before / (before - over)
            middle = less + (lean - less) * k
            p = self._aimed(want, opens, 0.0, middle, jaw)
            if past(p) is None or past(p) >= 0:
                less, before = middle, past(p)
            else:
                lean, over, q = middle, past(p), p
        return q

    @staticmethod
    def _refuse(xy, out):
        far = np.hypot(*xy)
        if out is None:
            raise CantReach(f"Too far away: {far:.0f} mm from the arm's base.")
        raise CantReach(f"Can't point down there ({far:.0f} mm from the base): past the {out[0].replace('_', ' ')} limit.")

    # ------------------------------------------------------------------ what's in the way

    def hold(self, kind):
        """What's in the jaw from now on: "cube", "bar", "standing bar" or None. It mustn't touch anything on the way either."""
        for name in HELD:
            self.m.geom(f"held {name}").contype[0] = 16 if name == kind else 0

    def place_others(self, blocks):
        """The blocks to stay off: (kind, centre, along, how high the table is there) for each, mm and rad."""
        free = {kind: list(range(MOST[kind])) for kind in OTHERS}
        for kind, centre, along, up in blocks:
            size = kind if kind in OTHERS else "cube"
            if free[size]:
                self.place(f"{size} {free[size].pop(0)}", centre, along, up)
        for size, left in free.items():
            for i in left:
                self.place(f"{size} {i}", (5000, 5000), 0)

    def place_thing(self, centre, along):
        self.place(self.thing, centre, along)

    def place(self, name, centre, along, up=0.0):
        """up: how high the joints say the table is there, mm."""
        body = self.m.body(name).mocapid[0]
        self.d.mocap_pos[body][2] = self.m.body(name).pos[2] + up / 1000
        self.d.mocap_pos[body][:2] = np.asarray(centre) / 1000
        self.d.mocap_quat[body] = [np.cos(along / 2), 0, 0, np.sin(along / 2)]

    def place_phone(self, camera):
        """camera: (x, y, height), mm. The pole is on the far side of it from the arm."""
        body = self.m.body("phone").mocapid[0]
        self.d.mocap_pos[body] = np.asarray(camera, float) / 1000
        self.d.mocap_quat[body] = [1, 0, 0, 0] if camera[1] >= 0 else [0, 0, 0, 1]

    def touching(self, q):
        """(how deep things are pushed into each other in m, what they are)."""
        self._pose(q)
        mujoco.mj_collision(self.m, self.d)     # only that: mj_forward works out the forces too
        depth, what = 0.0, set()
        for c in self.d.contact[:self.d.ncon]:
            if c.dist < 0:
                depth -= c.dist
                names = [self.m.body(self.m.geom_bodyid[g]).name for g in (c.geom1, c.geom2)]
                known = [self.names[n] for n in names if n in self.names] + ["table" for n in names if n == "world"]
                what.add(known[0] if known else "arm itself")
        return depth, what

    def blocked(self, stops):
        """What the arm would touch moving straight between these poses, or None. It may back out of a touch."""
        start = self.touching(stops[0])[0]
        for a, b in zip(stops, stops[1:]):
            for k in np.linspace(0, 1, max(2, int(np.ceil(np.abs(b - a).max() / SAMPLE)) + 1)):
                depth, what = self.touching(a + (b - a) * k)
                if depth > start + TOUCHING:
                    return " and the ".join(sorted(what))
        return None

    def raise_things(self, box, others):
        """For a while: the box and the other blocks this many mm higher, as the arm may hang that much too low."""
        for name, up in [("box", box), *((f"{kind} {i}", others) for kind in OTHERS for i in range(MOST[kind]))]:
            self.d.mocap_pos[self.m.body(name).mocapid[0]][2] += up / 1000

    def clear(self, stops, times):
        """Is the arm clear of everything at each of these poses, also when some joints are LATE? times: when it's at each, s.
        Things it's already touching at either end don't count."""
        lift, turn = [SHOULDER, ELBOW, FLEX], [PAN, ROLL]
        most = max(self.touching(stops[0])[0], self.touching(stops[-1])[0]) + TOUCHING
        for late in ((), lift, turn):
            q = stops.copy()
            for j in late:
                q[:, j] = np.interp(times - LATE, times, stops[:, j])
            if any(self.touching(p)[0] > most for p in (*q[::8], *q)):      # a rough look first, that's quicker
                return False
        return True

    def route(self, now, goal):
        """Poses from now to goal: fold up high, turn, then come down. Raises CantReach if every way is blocked."""
        now, goal = np.asarray(now, float), np.asarray(goal, float)
        turn = goal.copy()
        for j, v in UP.items():
            turn[j] = v
        why = None
        for order in [None, *permutations(UP)]:
            stops, q = [now], now.copy()
            for j in order or ():
                q = q.copy()
                q[j] = UP[j]
                stops.append(q)
            up = q.copy()
            for j, v in UP.items():
                up[j] = v
            stops += [up] if order is None else []
            why = self.blocked(stops)
            if why is None:
                break
        else:
            raise CantReach(f"Can't lift from here without touching the {why}. Move the arm by hand (T) and try again.")
        rest = [up, turn, goal]
        why = self.blocked(rest)
        if why:
            raise CantReach(f"The way there would touch the {why}.")
        return stops + rest[1:]
