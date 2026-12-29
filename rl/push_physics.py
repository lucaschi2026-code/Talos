"""A block that slides flat on the table and the closed fingertips that push it, seen from above. Plain JAX, for many games at once.

Everything is a rectangle in the plane: the block has a place, a turn and speeds, the fingertips just follow their target. Every few ms:
  1. where do the two rectangles touch? (the line that parts them best, then up to two points on it)
  2. small pushes, over and over, until nothing goes into each other and no friction is above its limit: the table's at the block's four
     bottom corners, the fingertips' at the touching points.
The weight doesn't matter: friction grows with it just like the block's inertia. Speeds therefore stand for pushes, too (per kg).
test_push_physics.py compares it with real MuJoCo.
"""

from typing import NamedTuple

import jax
import jax.numpy as jp

G = 9.81                        # m/s^2
ROUNDS = 6                      # times all the pushes are worked out again in one little step
SPREAD = 1.0                    # where the block stands: 1 on its corners like in MuJoCo, less for a base that's a bit round
PUSHED = 0.005                  # m: how high up the fingertips push it, in effect. It leans on its front corners from that
CORNERS = jp.array([[1.0, 1.0], [1.0, -1.0], [-1.0, 1.0], [-1.0, -1.0]])
CREEP = 0.010                   # m/s: sliding along the fingertips slower than this, friction is weaker. MuJoCo does that, as part of its
                                # friction holds the block's back down. 0 is like a MuJoCo with very hard contacts
FAR = 1.0                       # m: a gap that means "not touching"


class State(NamedTuple):
    tip: jp.ndarray             # the fingertips' x, y (m) and turn (rad)
    to: jp.ndarray              # where they were last told to go
    tip_speed: jp.ndarray       # m/s, m/s, rad/s
    block: jp.ndarray           # the block's x, y and turn
    speed: jp.ndarray
    rubs: jp.ndarray            # what the table did to each corner in the last little step, m/s
    push: jp.ndarray            # and the fingertips altogether


def rest(tip, block):
    """Both standing still."""
    return State(tip, tip, jp.zeros(3), block, jp.zeros(3), jp.zeros((4, 2)), jp.zeros(2))


def _axes(turn):
    c, s = jp.cos(turn), jp.sin(turn)
    return jp.array([[c, s], [-s, c]])          # its own x and y as rows


def _cross(r, p):
    return r[0] * p[1] - r[1] * p[0]


def _at(v, r):
    """How fast a point of something moves: r from its middle."""
    return jp.array([v[0] - v[2] * r[1], v[1] + v[2] * r[0]])


def touch(tip, tip_box, block, half):
    """tip_box: half its length and width, and how far forward of the tip point its middle is, m.
    -> (n from the fingertips to the block, two points, the gap at each: negative inside each other, FAR if it isn't one)."""
    a, b, tip_half = _axes(tip[2]), _axes(block[2]), tip_box[:2]
    middle_tip = tip[:2] + tip_box[2] * a[0]
    d = block[:2] - middle_tip
    turned = jp.abs(a @ b.T)
    along_a, along_b = a @ d, b @ d
    apart = jp.concatenate([jp.abs(along_a) - tip_half - turned @ half, jp.abs(along_b) - half - turned.T @ tip_half])
    best = jp.argmax(apart)
    mine, k = best < 2, best % 2                # whose side it is, and which
    pick = lambda x, y: jp.where(mine, x, y)    # noqa: E731
    side, size, other, other_size = pick(a, b), pick(tip_half, half), pick(b, a), pick(half, tip_half)
    d = pick(d, -d)                             # from the one with the side to the other one
    n = side[k] * jp.where(side[k] @ d < 0, -1.0, 1.0)
    t = side[1 - k]
    # the other one's side that faces it, cut off at the ends of this one's
    facing = other @ n
    j = jp.argmax(jp.abs(facing))
    middle = d - other[j] * jp.where(facing[j] < 0, -1.0, 1.0) * other_size[j]
    reach = other[1 - j] * other_size[1 - j]
    mid_t, half_t = middle @ t, reach @ t
    ends = mid_t + jp.array([-1.0, 1.0]) * jp.abs(half_t)
    cut = jp.clip(ends, -size[1 - k], size[1 - k])
    share = (cut - mid_t) / jp.where(jp.abs(half_t) < 1e-6, 1e-6, half_t)
    gap = (middle @ n + share * (reach @ n)) - size[k]
    points = pick(middle_tip, block[:2]) + cut[:, None] * t + (size[k] + gap / 2)[:, None] * n
    meets = (ends[0] < size[1 - k]) & (ends[1] > -size[1 - k])
    return n * pick(1.0, -1.0), points, jp.where(meets, gap, FAR)


def tick(s, tip_box, half, slip, h):
    """One little step of h s, with the fingertips moving at s.tip_speed."""
    n, points, gap = touch(s.tip, tip_box, s.block, half)
    t = jp.array([-n[1], n[0]])
    lazy = 3 / (half @ half)                    # 1 / its inertia (per kg)
    own = _axes(s.block[2])
    feet = (CORNERS * half * SPREAD) @ own
    # the friction pulls it back below, the fingertips push higher up: the front corners carry more
    lean = own @ (-half[1] * s.rubs.sum(0) + (PUSHED - half[1]) * s.push) / (G * h)
    limit = slip[0] * G * h / 4 * jp.maximum(1 + (CORNERS * lean / (half * SPREAD)).sum(1), 0)
    give = 1 / (1 + lazy * (feet[0] @ feet[0]))
    arms = points - s.block[:2]
    tip_v = jax.vmap(lambda p: _at(s.tip_speed, p - s.tip[:2]))(points)
    turn_n, turn_t = _cross(arms.T, n), _cross(arms.T, t)
    give_n, give_t = 1 / (1 + lazy * turn_n ** 2), 1 / (1 + lazy * turn_t ** 2)
    may = jp.maximum(gap, 0) / h                # how fast it may still come closer
    on = gap < 0.5 * FAR

    def pushed(v, p, turning):
        return v + jp.array([p[0], p[1], lazy * turning])

    v = pushed(s.speed, s.rubs.sum(0), _cross(feet.T, s.rubs.T).sum())
    rubs, hits, drags = list(s.rubs), [jp.array(0.0)] * 2, [jp.array(0.0)] * 2
    for _ in range(ROUNDS):
        for i in range(4):
            p = rubs[i] - give * _at(v, feet[i])
            p = p * jp.minimum(1, limit[i] / jp.sqrt(p @ p + 1e-16))
            v, rubs[i] = pushed(v, p - rubs[i], _cross(feet[i], p - rubs[i])), p
        for i in range(2):
            most = slip[1] * hits[i]
            soft = CREEP / jp.maximum(most, 1e-6)
            p = jp.clip(drags[i] - ((_at(v, arms[i]) - tip_v[i]) @ t + soft * drags[i]) / (1 / give_t[i] + soft), -most, most)
            v, drags[i] = pushed(v, (p - drags[i]) * t, (p - drags[i]) * turn_t[i]), p
        for i in range(2):
            p = jp.maximum(hits[i] - give_n[i] * ((_at(v, arms[i]) - tip_v[i]) @ n + may[i]), 0) * on[i]
            v, hits[i] = pushed(v, (p - hits[i]) * n, (p - hits[i]) * turn_n[i]), p
    out = 0.3 * jp.clip(-gap.min(), 0, 0.003)   # still a little inside: put it outside, without giving it speed
    block = s.block + h * v + jp.array([out * n[0], out * n[1], 0.0])
    return s._replace(tip=s.tip + h * s.tip_speed, block=block, speed=v, rubs=jp.stack(rubs),
                      push=(hits[0] + hits[1]) * n + (drags[0] + drags[1]) * t)


def go(s, to, tip_box, half, slip, late, time, steps):
    """The fingertips' target glides from where it was to `to` in `time` s, and they trail it by `late` s."""
    h = time / steps

    def one(s, i):
        want = s.to + (to - s.to) * (i + 1) / steps
        s = s._replace(tip_speed=(want - s.tip) * (1 - jp.exp(-h / late)) / h)
        return tick(s, tip_box, half, slip, h), None
    return jax.lax.scan(one, s, jp.arange(steps))[0]._replace(to=to)
