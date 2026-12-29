"""The pushing game: the closed gripper slides a block across the table to a spot. Seen from above, many games at once.

Only the closed fingertips are in here, not the whole arm. The player says which way they should go, ten times a second, and
cv/reach.py works out the joints from that on the real arm, which also keeps them off the table. push_check.py plays it with the whole arm.
The physics is in push_physics.py.

Things that differ from the real arm are picked again for every game: friction, weight, how late the arm is, how far off the
aim is, how old the picture is. The player also only sees what the phone sees: not the block when the arm hangs in front of it.

The arm's frame like in cv/, but in metres: x forward, y left, z up.
"""

from typing import NamedTuple

import jax
import jax.numpy as jp

import push_physics

DT, SUBSTEPS = 0.1, 20          # s between decisions, physics steps in one
SPEED = 0.08                    # m/s of the fingertips at most
STEPS = 150                     # decisions in one game: 15 s
TIP = jp.array([0.0095, 0.010, 0.030])          # m: half of the closed fingertips: forward, left, up
TIP_X = -0.0015                 # m: their middle is this far forward of the tip point (so a little behind it)
LOW = 0.008                     # m: their lowest edge above the table
REACH, WAYS = (0.155, 0.305), (jp.radians(-60), jp.radians(22))         # m, rad: where the fingertips may go. Further left is the box
SPOTS, TO = (0.185, 0.275), (jp.radians(-50), jp.radians(12))           # the same for the block and the spot
APART = (0.03, 0.16)            # m: how far the block starts from the spot
HALF = 0.0125                   # m: half a cube. A bar is twice as long
CAMERA = jp.array([0.169, -0.241, 0.533])       # m: the phone
SEEN_FROM = 0.3                 # the phone finds the block when it sees at least this share of it
# What differs from game to game is wider than what was measured on the arm, on purpose: practice should be harder than the real thing
SLIP, LATE = (0.12, 0.55), (0.08, 0.28)         # friction, and s: how late the arm is (measured: 0.10 to 0.24)
OFF, WAVE = 0.0015, 0.0025      # m: how far off the fingertips are: the same everywhere (typical), and what changes with the place
                                # (measured: 0.0006 and 0.0018)
WAVES, CLOSE = (0.08, 0.16), 0.180              # m: from one wave to the next. Twice as far off when they're closer to the base than CLOSE
WANDER, WANDER_FOR = 0.0016, 0.5                # m, s: how far they stray from the told path, x and y each (typical), and for how long
ASTRAY = 0.007                  # m: and at most
OLD, OLDER = 2, 0.8             # decisions: a picture is this old, and this often one more
THERE = 0.010                   # m: this close to the spot counts
FRAMES = 3                      # how many moments the player remembers
FRAME, STILL = 11, 14           # numbers in one of those, and numbers that come once


class World(NamedTuple):
    """What's different from game to game."""
    long: jp.ndarray            # how many times as long as wide the block is: 1 or 2
    size: jp.ndarray            # m: half its length, width and height
    slip: jp.ndarray            # friction on the table, and against the fingertips
    mass: jp.ndarray            # kg. Makes no difference when it slides flat
    late: jp.ndarray            # s: how far the arm trails behind what it's told
    off: jp.ndarray             # how far the fingertips really are from where the arm and the camera think, x and y: see off()
    skips: jp.ndarray           # how often there's no new picture in time
    camera: jp.ndarray


class Game(NamedTuple):
    data: push_physics.State
    world: World
    goal: jp.ndarray
    told: jp.ndarray            # where the fingertips were told to go, m
    poses: jp.ndarray           # the block's last few places: x, y, turn, whether the phone could see it
    seen: jp.ndarray            # where the player thinks the block is
    age: jp.ndarray             # s since it last saw it
    frames: jp.ndarray
    last: jp.ndarray            # what the player said before
    wander: jp.ndarray          # m: how far the fingertips stray from where they're told to go right now
    t: jp.ndarray
    key: jp.ndarray


def spot(key, reach=SPOTS, ways=TO):
    a, b = jax.random.split(key)
    r, w = jax.random.uniform(a, minval=reach[0], maxval=reach[1]), jax.random.uniform(b, minval=ways[0], maxval=ways[1])
    return r * jp.array([jp.cos(w), jp.sin(w)])


def inside(xy):
    """The nearest place the fingertips may go."""
    r, w = jp.clip(jp.linalg.norm(xy), *REACH), jp.clip(jp.arctan2(xy[1], xy[0]), *WAYS)
    return r * jp.array([jp.cos(w), jp.sin(w)])


def _first(key, near, least, most, reach=SPOTS, ways=TO):
    """A random spot that's between least and most away from `near`: the best of 16 tries."""
    tries = jax.vmap(lambda k: spot(k, reach, ways))(jax.random.split(key, 16))
    far = jp.linalg.norm(tries - near, axis=1)
    wrong = jp.maximum(least - far, 0) + jp.maximum(far - most, 0)
    return tries[jp.argmin(wrong)]


def pose(data):
    """The block's x, y and turn."""
    return data.block


def tip(data):
    """Where the fingertips really are: x and y."""
    return data.tip[:2]


def off(w, tip):
    """How far the fingertips really are from where the arm and the camera think, m. Depends on where they are."""
    much = 1 + jp.clip((CLOSE + 0.005 - jp.linalg.norm(tip)) / 0.01, 0, 1)
    return much * (w.off[:, 0] + WAVE * jp.sin(w.off[:, 1:3] @ tip + w.off[:, 3]))


LOOK = jp.array([[i, j, k] for i in (-0.67, 0, 0.67) for j in (-0.67, 0, 0.67) for k in (1.2,)])
# ^ points in the block, of half its size
# Where the wrist and the elbow are when the fingertips are this far out, 10 mm up, from cv/reach.py. m: far, wrist out, up, elbow out, up
ARM = jp.array([[0.15, 0.150, 0.179, 0.022, 0.222], [0.17, 0.170, 0.179, 0.040, 0.217], [0.19, 0.190, 0.179, 0.058, 0.208],
                [0.21, 0.210, 0.179, 0.076, 0.196], [0.23, 0.230, 0.179, 0.095, 0.174], [0.25, 0.238, 0.179, 0.104, 0.159],
                [0.27, 0.239, 0.176, 0.106, 0.155], [0.29, 0.241, 0.172, 0.107, 0.153], [0.31, 0.242, 0.165, 0.108, 0.150]])
# Boxes that hide what the real shapes hide, m: from, to. Along the line, across it (up or out), to the left.
GRIP = jp.array([[[-.010, -.015, -.023], [.117, -.013, -.004]], [[.0594, -.024, -.022], [.0619, .018, .020]],
                 [[.110, -.035, -.018], [.183, .013, .019]]])               # on the line from the fingertips to the wrist
FORE = jp.array([[[.006, -.043, -.008], [.130, .010, .011]]])       # and on to the elbow


def visible(at, size, tip, camera):
    """How much of the block the phone can see past the gripper and the forearm, 0 to 1."""
    c, s, far = jp.cos(at[2]), jp.sin(at[2]), jp.linalg.norm(tip)
    (wx, wy), p = tip / far, LOOK * size
    p = jp.column_stack([at[0] + c * p[:, 0] - s * p[:, 1], at[1] + s * p[:, 0] + c * p[:, 1], p[:, 2]])
    turn = jp.array([[wx, -wy, 0], [wy, wx, 0], [0, 0, 1]])          # from here on: out, left, up from the arm
    p, ray = p @ turn, (camera - p) @ turn
    wo, wz, eo, ez = (jp.interp(far, ARM[:, 0], ARM[:, i]) for i in range(1, 5))
    hidden = jp.zeros(len(p), bool)
    for a, b, boxes in ((jp.array([far, 0.010]), jp.array([wo, wz]), GRIP), (jp.array([wo, wz]), jp.array([eo, ez]), FORE)):
        u, v = (b - a) / jp.linalg.norm(b - a)
        axes = jp.array([[u, v, 0], [0, 0, 1], [v, -u, 0]])          # out, left, up -> along, across, left
        o, d = (p - jp.array([a[0], 0, a[1]])) @ axes, ray @ axes
        t = (boxes[:, :, None] - o) / d
        hidden |= (jp.maximum(t.min(1).max(-1), 0) < jp.minimum(t.max(1).min(-1), 1)).any(0)
    return 1 - hidden.mean()


def _look(g, key):
    """The picture that comes in now: a little old, not always in time, a few mm off, and without the block if it's hidden."""
    a, b, c = jax.random.split(key, 3)
    late = OLD + jax.random.bernoulli(c, OLDER)
    old = g.poses[late]
    good = (old[3] >= SEEN_FROM) & (jax.random.uniform(a) > g.world.skips)
    noise = jax.random.normal(b, (3,)) * jp.array([0.0005, 0.0005, 0.025]) * (1 + 3 * (1 - old[3]))
    return g._replace(seen=jp.where(good, old[:3] + noise, g.seen), age=jp.where(good, late * DT, g.age + DT))


def frame(tip, seen, goal, long):
    """One moment, as the player gets it. Also used on the real arm, so only things that are known there."""
    x, y, turn = seen
    return jp.array([*(tip - seen[:2]) * 10, *(goal - seen[:2]) * 10, *(goal - tip) * 5,
                     jp.cos(4 * turn), jp.sin(4 * turn), (long - 1) * jp.cos(2 * turn), (long - 1) * jp.sin(2 * turn),
                     jp.linalg.norm(goal - seen[:2]) * 10])


def still(tip, seen, told, last, age, long):
    way = jp.arctan2(tip[1], tip[0])
    return jp.array([*(tip * 5), *(seen[:2] * 5), *(told - tip) * 20, *last, jp.minimum(age, 2.0), long - 1,
                     jp.cos(way), jp.sin(way), jp.linalg.norm(tip) * 5, jp.linalg.norm(tip - seen[:2]) * 10])


def observe(g):
    """(what the player sees, and what only the judge that trains it sees)."""
    at_tip = tip(g.data)
    thinks = at_tip - off(g.world, at_tip)
    now = still(thinks, g.seen, g.told, g.last, g.age, g.world.long)
    at = pose(g.data)
    w = g.world
    truth = jp.array([*(at_tip - at[:2]) * 10, *(g.goal - at[:2]) * 10, jp.cos(4 * at[2]), jp.sin(4 * at[2]), jp.cos(2 * at[2]), jp.sin(2 * at[2]),
                      *g.data.speed[:2] * 10, *g.data.tip_speed[:2] * 10, w.slip[0] * 3, w.slip[1] * 3, w.late * 5,
                      *off(w, at_tip) * 200, g.t / STEPS])
    own = jp.concatenate([g.frames.ravel(), now])
    return own, jp.concatenate([own, truth])


SEES = FRAMES * FRAME + STILL
KNOWS = SEES + 18


def start(key):
    ks = jax.random.split(key, 16)
    u = lambda i, a, b, shape=(): jax.random.uniform(ks[i], shape, minval=a, maxval=b)     # noqa: E731
    long = 1.0 + jax.random.bernoulli(ks[0])
    way, length = u(14, 0, 2 * jp.pi, (2,)), u(15, *WAVES, (2,))
    world = World(long=long, size=jp.array([HALF * long, HALF, HALF]) + u(1, -0.0004, 0.0004, (3,)),
                  slip=jp.array([u(2, *SLIP), u(3, *SLIP)]), mass=u(4, 0.009, 0.013) * long * 1.3, late=u(5, *LATE),
                  off=jp.column_stack([jax.random.normal(ks[6], (2,)) * OFF, 2 * jp.pi / length * jp.cos(way), 2 * jp.pi / length * jp.sin(way),
                                       u(9, 0, 2 * jp.pi, (2,))]),
                  skips=u(8, 0.25, 0.45), camera=CAMERA + u(7, -1, 1, (3,)) * jp.array([0.03, 0.03, 0.005]))
    goal = spot(ks[10])
    at = _first(ks[11], goal, *APART)
    turn = u(12, -jp.pi, jp.pi)
    begin = _first(ks[13], at, 0.05, 0.12, REACH, WAYS)
    data = push_physics.rest(jp.array([*begin, jp.arctan2(begin[1], begin[0])]), jp.array([*at, turn]))
    seen, thinks = jp.array([*at, turn]), begin - off(world, begin)
    g = Game(data, world, goal, thinks, jp.tile(jp.array([*seen, 1.0]), (4, 1)), seen, jp.array(0.0),
             jp.tile(frame(thinks, seen, goal, long), (FRAMES, 1)), jp.zeros(2), jp.zeros(2), jp.array(0),
             jax.random.key_data(jax.random.fold_in(key, 7)))
    return g


def step(g, action):
    """One decision: action is how fast to go forward and left, -1 to 1. -> (game, reward, over for good, dict)."""
    key, look, stray = jax.random.split(jax.random.wrap_key_data(g.key), 3)
    w, action = g.world, jp.clip(action, -1, 1)
    told = inside(g.told + action * SPEED * DT)
    keeps = jp.exp(-DT / WANDER_FOR)
    wander = keeps * g.wander + jp.sqrt(1 - keeps ** 2) * WANDER * jax.random.normal(stray, (2,))
    wander = wander * jp.minimum(1, ASTRAY / (jp.linalg.norm(wander) + 1e-9))
    goes = told + off(w, told) + wander
    want = jp.array([*goes, jp.arctan2(goes[1], goes[0])])
    was, tip_was = pose(g.data), tip(g.data)
    data = push_physics.go(g.data, want, jp.array([*TIP[:2], TIP_X]), w.size[:2], w.slip, w.late, DT, SUBSTEPS)
    at, there = pose(data), tip(data)
    see = visible(at, w.size, there, w.camera)
    g = g._replace(data=data, told=told, wander=wander, t=g.t + 1, key=jax.random.key_data(key),
                   poses=jp.concatenate([jp.array([[*at, see]]), g.poses[:-1]]))
    g = _look(g, look)
    g = g._replace(frames=jp.concatenate([frame(there - off(w, there), g.seen, g.goal, w.long)[None], g.frames[:-1]]))

    before, far = jp.linalg.norm(was[:2] - g.goal), jp.linalg.norm(at[:2] - g.goal)
    r = jp.linalg.norm(at[:2])
    lost = (r < 0.150) | (r > 0.315) | (jp.arctan2(at[1], at[0]) > jp.radians(24)) | (jp.arctan2(at[1], at[0]) < jp.radians(-65)) \
        | ~jp.isfinite(at).all()
    def astray(at, tip):
        """How far the fingertips are from behind the block, where they can push it to the spot, m. Matters less close to the spot."""
        out = g.goal - at[:2]
        far = jp.linalg.norm(out) + 1e-6
        behind = at[:2] - out / far * (HALF * w.long + 0.010)
        return jp.minimum(jp.linalg.norm(tip - behind), 0.08) * jp.minimum(far / 0.03, 1)
    reward = (30 * (before - far)                               # closer to the spot
              + 10 * (astray(was, tip_was) - astray(at, there))                 # getting behind the block
              + 0.4 * jp.exp(-(far / 0.012) ** 2)               # being there
              + 0.3 * jp.exp(-(far / 0.005) ** 2)               # and right on it, or it stops just short
              - 0.1 * jp.minimum(far / 0.05, 1)                 # not being there: giving up doesn't pay
              - 0.01 * jp.sum(action ** 2) - 0.02 * jp.sum((action - g.last) ** 2)             # calmly
              - 0.02 * (see < SEEN_FROM) - 5.0 * lost)
    reward = jp.where(jp.isfinite(reward), reward, -5.0)
    g = g._replace(last=action)
    return g, reward, lost, dict(far=far, there=far < THERE, see=see)
