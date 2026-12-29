"""Checks of train.py on a tiny made-up game (move the fingertips to the spot, nothing to push), in under a minute:
    python rl/test_train.py
"""

import json
import pickle
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace
from typing import NamedTuple

import train  # noqa: I001  first: it says how many devices JAX makes of the processor
import jax
import jax.numpy as jp
import numpy as np

import player
import push_env


class Game(NamedTuple):
    tip: jp.ndarray
    goal: jp.ndarray
    seen: jp.ndarray
    frames: jp.ndarray
    last: jp.ndarray
    t: jp.ndarray


FAST = 0.03                     # m in one decision


def start(key):
    a, b, c = jax.random.split(key, 3)
    tip, goal, seen = push_env.spot(a), push_env.spot(b), jp.array([*push_env.spot(c), 0.3])
    return Game(tip, goal, seen, jp.tile(push_env.frame(tip, seen, goal, 1.0), (push_env.FRAMES, 1)), jp.zeros(2), jp.array(0))


def step(g, action):
    action = jp.clip(action, -1, 1)
    tip = g.tip + action * FAST
    far, lost = jp.linalg.norm(tip - g.goal), jp.abs(tip).max() > 0.5
    frames = jp.concatenate([push_env.frame(tip, g.seen, g.goal, 1.0)[None], g.frames[:-1]])
    reward = 30 * (jp.linalg.norm(g.tip - g.goal) - far) + (far < 0.01) - 5.0 * lost
    return g._replace(tip=tip, frames=frames, last=action, t=g.t + 1), reward, lost, dict(far=far, there=far < 0.01, see=jp.array(1.0))


def observe(g):
    own = jp.concatenate([g.frames.ravel(), push_env.still(g.tip, g.seen, g.tip, g.last, jp.array(0.0), 1.0)])
    return own, jp.concatenate([own, jp.array([g.t / 30])])


TINY = SimpleNamespace(start=start, step=step, observe=observe, SEES=push_env.SEES, KNOWS=push_env.SEES + 1, STEPS=30, DT=0.1,
                       THERE=0.01, FRAMES=push_env.FRAMES)


class Sleepy:
    """A clock that jumps an hour ahead in the middle of the training, like when the laptop sleeps."""
    sleep, asked = staticmethod(time.sleep), 0

    def time(self):
        self.asked += 1
        return time.time() + 3600 * (self.asked > 60)


def check_learns_and_goes_on(out):
    many = 256 * train.ROUND
    run = lambda rounds: train.main(["--games", "256", "--steps", str(rounds * many), "--out", str(out), "--every", "99"], TINY)   # noqa: E731
    before = run(1)
    old = pickle.loads((out / "training.pkl").read_bytes())
    train.time = clock = Sleepy()
    after = run(60)
    train.time = time
    new = pickle.loads((out / "training.pkl").read_bytes())
    assert before["there"] < 0.3 and after["there"] > 0.9 and after["lost"] == 0, (before, after)
    log = [json.loads(line) for line in (out / "log.jsonl").read_text().splitlines()]
    assert clock.asked > 60 and log[-1]["minutes"] < 5, "an hour asleep must not count as training"
    assert [r["steps"] for r in log] == [many, 60 * many] and old["steps"] == many
    counts = [int(v) for v in new["leaves"] if v.ndim == 0]             # Adam's counters: they went on too
    assert set(counts) == {60 * train.PASSES * train.PARTS}, counts
    assert run(60) == after, "a run that's finished must not change anything"
    assert not list(out.glob("*.part"))


def check_same_player(out):
    """player.py against the nets that were saved, through a whole game."""
    leaves = pickle.loads((out / "training.pkl").read_bytes())["leaves"]
    layers = [(leaves[2 * i], leaves[2 * i + 1]) for i in range(len(train.PLAYER) + 1)]
    p, g, worst = player.Player(out / "player.npz"), start(jax.random.key(5)), 0
    for _ in range(TINY.STEPS):
        want = jp.clip(train.net(layers, observe(g)[0]), -1, 1)
        got = p(g.tip, g.seen, g.tip, g.goal, 0.0, 1.0)
        worst = max(worst, float(np.abs(got - want).max()))
        g = step(g, want)[0]
    assert worst < 1e-4, worst
    print(f"player.py differs by at most {worst:.1e}")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as d:
        check_learns_and_goes_on(Path(d))
        check_same_player(Path(d))
    print("ok")
