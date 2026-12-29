"""Is push_physics.py right? The same random pushes in it and in real MuJoCo (1 ms steps), then how far apart the blocks end up.

    python test_push_physics.py [pushes]        # 100 take under a minute
"""

import sys
import time

import jax
import jax.numpy as jp
import mujoco
import numpy as np

import push_env as env
import push_physics

PUSHES, LASTS = 100, 30         # how many, and decisions in one: 3 s
BOX = np.array([*env.TIP[:2], env.TIP_X])        # m: the fingertips from above
MS = 0.001                      # s: one step in MuJoCo

XML = """<mujoco><option timestep="{ms}" integrator="implicitfast" cone="elliptic"/>
<worldbody><geom type="plane" size="1 1 .1" friction="{table} .005 .0001"/>
<body pos="0 0 {up}"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="hinge" axis="0 0 1"/>
<geom type="box" size="{tip}" pos="{ahead} 0 0" mass="1000" contype="2" conaffinity="0" friction="{grip} .005 .0001" priority="1" {soft}/></body>
<body pos="0.2 0 {high}"><freejoint/>
<geom type="box" size="{block}" mass="{mass}" contype="1" conaffinity="3" friction="{table} .005 .0001" {soft}/></body></worldbody></mujoco>"""
# MuJoCo takes the larger friction of the two things that touch. priority="1" makes the fingertips' own one count instead


def pushes(many, seed=0):
    """Random blocks and where the fingertips are told to go: towards the block, more or less off its middle, on a bent path."""
    r = np.random.default_rng(seed)
    long = 1.0 + (np.arange(many) % 2)
    size = np.c_[env.HALF * long, np.full(many, env.HALF), np.full(many, env.HALF)] + r.uniform(-0.0004, 0.0004, (many, 3))
    block = np.c_[r.uniform(0.2, 0.26, many), r.uniform(-0.1, 0.03, many), r.uniform(-np.pi, np.pi, many)]
    block[::4, 2] = np.arctan2(block[::4, 1], block[::4, 0]) + r.integers(0, 4, len(block[::4])) * np.pi / 2    # square to the fingertips
    way = r.uniform(-np.pi, np.pi, many)
    way[::4] = block[::4, 2] + r.integers(0, 4, len(way[::4])) * np.pi / 2
    aside, speed = r.uniform(-0.018, 0.018, many) * (0.6 + 0.4 * long), r.uniform(0.03, env.SPEED, many)
    out = np.c_[np.cos(way), np.sin(way)]
    at = block[:, :2] - 0.048 * out + aside[:, None] * np.c_[-out[:, 1], out[:, 0]]
    bend = r.uniform(-0.6, 0.6, many)                   # rad/s
    told = [at]
    for k in range(LASTS):
        w = way + bend * np.maximum(k * env.DT - 0.6, 0)
        told.append(told[-1] + (speed * env.DT)[:, None] * np.c_[np.cos(w), np.sin(w)])
    told = np.stack(told, 1)
    told = np.concatenate([told, np.arctan2(told[..., 1:], told[..., :1])], 2)
    return dict(size=size, block=block, told=told, slip=r.uniform(0.15, 0.5, (many, 2)), late=r.uniform(0.04, 0.24, many),
                mass=r.uniform(0.012, 0.017, many) * long)


def ours(p, substeps=env.SUBSTEPS):
    """-> the block's place after every decision, and the furthest that anything was inside the block, m."""
    def one(block, size, told, slip, late):
        def f(s, to):
            s = push_physics.go(s, to, BOX, size[:2], slip, late, env.DT, substeps)
            return s, (s.block, push_physics.touch(s.tip, BOX, s.block, size[:2])[2].min())
        return jax.lax.scan(f, push_physics.rest(told[0], block), told[1:])[1]
    places, gaps = jax.jit(jax.vmap(one))(*(jp.array(p[k]) for k in ("block", "size", "told", "slip", "late")))
    return np.array(places), -float(gaps.min())


def mujocos(p, ms=MS, soft=""):
    """The same in MuJoCo. The fingertips are put where they should be before every step."""
    places = []
    for size, block, told, slip, late, mass in zip(*(p[k] for k in ("size", "block", "told", "slip", "late", "mass"))):
        m = mujoco.MjModel.from_xml_string(XML.format(
            ms=ms, up=env.LOW + float(env.TIP[2]), tip="{} {} {}".format(*env.TIP), block="{} {} {}".format(*size), high=size[2],
            ahead=env.TIP_X, table=slip[0], grip=slip[1], mass=mass, soft=soft))
        d = mujoco.MjData(m)
        tip = told[0].copy()
        d.qpos[3:] = [*block[:2], size[2], np.cos(block[2] / 2), 0, 0, np.sin(block[2] / 2)]
        steps, gets, path = round(env.DT / ms), 1 - np.exp(-ms / late), []
        for was, to in zip(told[:-1], told[1:]):
            for i in range(steps):
                goes = tip + (was + (to - was) * (i + 1) / steps - tip) * gets
                d.qpos[:3], d.qvel[:3] = tip, (goes - tip) / ms
                mujoco.mj_step(m, d)
                tip = goes
            w, x, y, z = d.qpos[6:10]
            path.append([d.qpos[3], d.qpos[4], np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])
        places.append(path)
    return np.array(places)


def apart(a, b, p):
    """-> how far the block moved (mm), how far apart the two ends are (mm and deg), and the turn itself (deg)."""
    moved = np.linalg.norm(b[:, -1, :2] - p["block"][:, :2], axis=1) * 1000
    turn = lambda v: np.degrees(np.abs((v + np.pi) % (2 * np.pi) - np.pi))      # noqa: E731
    return moved, np.linalg.norm(a[:, -1, :2] - b[:, -1, :2], axis=1) * 1000, turn(a[:, -1, 2] - b[:, -1, 2]), turn(b[:, -1, 2] - p["block"][:, 2])


def say(name, a, b, p):
    moved, off, turn, turned = apart(a, b, p)
    hit = moved > 5
    share = off[hit] / moved[hit]
    q = lambda v: "median {:.1f}, 90 % under {:.1f}".format(*np.percentile(v, [50, 90]))        # noqa: E731
    print(f"{name}: {hit.sum()} of {len(hit)} blocks moved, {np.median(moved[hit]):.0f} mm and {np.median(turned[hit]):.0f} deg. Apart in the end: "
          f"{q(off[hit])} mm ({q(share * 100)} % of the way), {q(turn[hit])} deg")
    return np.median(share), np.percentile(share, 90), np.median(turn[hit])


def speed(many=2048, decisions=50):
    """Decisions per second of the whole game."""
    @jax.jit
    def play(g, key):
        def f(g, k):
            g, reward, lost, _ = jax.vmap(env.step)(g, jax.random.uniform(k, (many, 2), minval=-1, maxval=1))
            return g, jp.isfinite(reward).all() & jp.isfinite(jax.vmap(env.observe)(g)[1]).all()
        return jax.lax.scan(f, g, jax.random.split(key, decisions))
    g = jax.jit(jax.vmap(env.start))(jax.random.split(jax.random.key(0), many))
    g, fine = play(g, jax.random.key(1))
    assert fine.all()
    t = time.time()
    g, fine = play(g, jax.random.key(2))
    assert fine.all()
    return many * decisions / (time.time() - t)


def test_like_mujoco(many=PUSHES):
    p = pushes(many)
    a, inside = ours(p)
    middle, most, turn = say("ours and MuJoCo", a, mujocos(p), p)
    print(f"deepest inside each other: {inside * 1000:.2f} mm")
    assert np.isfinite(a).all() and inside < 0.001
    assert middle < 0.10 and most < 0.40 and turn < 8


def test_games(many=2000):
    """Whole games, half of them chasing the block and the others at random: no NaN, and the numbers that differ are as meant."""
    def one(raw):
        key = jax.random.wrap_key_data(raw)

        def f(g, k):
            a, b = jax.random.split(k)
            to = env.pose(g.data)[:2] - env.tip(g.data)
            chase = to / (jp.linalg.norm(to) + 1e-9) + jax.random.normal(a, (2,)) * 0.5
            g, reward, _, about = env.step(g, jp.where(raw[1] % 2, chase, jax.random.uniform(b, (2,), minval=-1.5, maxval=1.5)))
            own, everything = env.observe(g)
            return g, (jp.isfinite(everything).all() & jp.isfinite(reward), about["see"], g.age, jp.linalg.norm(env.off(g.world, env.tip(g.data))),
                       jp.linalg.norm(g.wander), jp.linalg.norm(g.data.speed[:2]))
        return jax.lax.scan(f, env.start(key), jax.random.split(jax.random.fold_in(key, 1), env.STEPS))[1]
    keys = jax.random.key_data(jax.random.split(jax.random.key(3), many))
    fine, see, age, off, wander, fast = map(np.array, jax.jit(jax.vmap(one))(keys))
    rms = lambda v: np.sqrt((v ** 2).mean()) * 1000         # noqa: E731
    print(f"{many} games: all finite {fine.all()}, block seen {(see >= env.SEEN_FROM).mean():.0%}, picture {np.median(age):.1f} s old, "
          f"off {rms(off):.1f} mm, straying {rms(wander):.1f} (most {wander.max() * 1000:.1f}) mm, block at most {fast.max():.2f} m/s")
    assert fine.all() and fast.max() < 0.5


def test_never_through():
    """Hard shoves back and forth, straight at the block: the fingertips never get into it, and it never flies off."""
    p = pushes(2000, seed=1)
    k = np.arange(LASTS + 1)
    there = p["told"][:, :1, :2] + (p["block"][:, None, :2] - p["told"][:, :1, :2]) * (np.abs((k + 10) % 20 - 10) / 5)[None, :, None]
    p["told"] = np.concatenate([there, np.arctan2(there[..., 1:], there[..., :1])], 2)
    a, inside = ours(p)
    steps = np.linalg.norm(np.diff(a[..., :2], axis=1), axis=2).max()
    print(f"shoves: deepest inside {inside * 1000:.2f} mm, furthest in one decision {steps * 1000:.0f} mm")
    assert np.isfinite(a).all() and inside < 0.001 and steps < 0.04


if __name__ == "__main__":
    test_games()
    test_never_through()
    test_like_mujoco(int(sys.argv[1]) if len(sys.argv) > 1 else PUSHES)
    print(f"{speed():,.0f} decisions/s")
