"""Teach the player to push blocks (PPO, in plain JAX): thousands of games at once, a player that tries things, and a judge that
guesses how well a game will go. What went better than the judge guessed, the player does more often.

    python rl/train.py --out rl/runs/first --minutes 30         # started again with the same --out it goes on from there

--steps and --minutes are totals, earlier runs with the same --out included. In OUT afterwards:
    player.npz      the player, for player.py       log.jsonl       one line per exam
    training.pkl    everything needed to go on

In a notebook: import train; train.main(["--out", "/content/drive/MyDrive/talos", "--minutes", "60"])
"""

import argparse
import json
import os
import pickle
import time
from pathlib import Path
from typing import NamedTuple

import numpy as np

# JAX uses hardly more than one core for many small steps. As 8 "devices" with their own games it's six times as fast. No matter on a GPU.
CORES = min(8, 2 ** int(np.log2(os.cpu_count() or 1)))
os.environ.setdefault("XLA_FLAGS", f"--xla_force_host_platform_device_count={CORES}")

import jax  # noqa: E402
import jax.numpy as jp  # noqa: E402
import optax  # noqa: E402
from jax.sharding import PartitionSpec  # noqa: E402

ROUND = 32                      # decisions of every game between two lessons
PASSES, PARTS = 4, 16           # how often a lesson goes over them, and in how many pieces
LATER, BLUR = 0.98, 0.95        # what a reward one decision later is worth, and GAE's lambda
CLIP = 0.2                      # how far one lesson may move the player
RATE = 1e-3                     # learning rate at the start, falls to nearly 0
ENTROPY = 0.003                 # how much trying things is worth in itself
SPREAD = 0.5                    # how wildly it tries things at the start, in actions
SCALE = 0.1                     # the judge's numbers are this times the reward
PLAYER, JUDGE = (128, 128), (128, 128)     # neurons in each layer
EXAM = 512                      # games in an exam, always the same ones
LAST = 10                       # decisions at the end during which the block has to be on the spot: 1 s


class Nets(NamedTuple):
    player: list                # (weights, offsets) of every layer
    spread: jp.ndarray          # log of how far from the player's action it tries
    judge: list


def layers(key, sizes, last):
    """Random layers: orthogonal weights, the last ones small."""
    ks = jax.random.split(key, len(sizes) - 1)
    make = jax.nn.initializers.orthogonal
    return [(make(last if i == len(ks) - 1 else 2 ** 0.5)(k, (a, b)), jp.zeros(b))
            for i, (k, a, b) in enumerate(zip(ks, sizes[:-1], sizes[1:]))]


def net(layers, x):
    for w, b in layers[:-1]:
        x = jax.nn.elu(x @ w + b)
    w, b = layers[-1]
    return x @ w + b


def clean(x):
    """A broken game must not break the nets too."""
    return jp.clip(jp.nan_to_num(x, nan=0.0, posinf=10.0, neginf=-10.0), -10, 10)


def chance(mean, spread, action):
    """Log of how likely the player was to do this."""
    return (-0.5 * ((action - mean) / jp.exp(spread)) ** 2 - spread - 0.5 * jp.log(2 * jp.pi)).sum(-1)


def make(env, games):
    """-> (new nets, optimiser, start the games, one round of playing and learning, exam), the last three compiled.
    Every device plays its share of the games; they learn together."""
    devices = len(jax.devices())
    if games % devices or EXAM % devices or ROUND * games // devices < PARTS:
        raise SystemExit(f"--games has to be a multiple of {devices}, and not too small.")
    games //= devices                                           # from here on: on this device
    mesh = jax.make_mesh((devices,), ("devices",))
    same, own = PartitionSpec(), PartitionSpec("devices")       # the same everywhere, or everyone their own
    split = lambda f, takes, gives: jax.jit(jax.shard_map(f, mesh=mesh, in_specs=takes, out_specs=gives))      # noqa: E731
    mine = lambda key: jax.random.fold_in(key, jax.lax.axis_index("devices"))       # noqa: E731

    def apart(x):
        """The same numbers, but JAX now knows that they may differ between devices."""
        yes = jax.lax.pcast(jp.array(True), "devices", to="varying")
        return jax.tree.map(lambda v: jp.where(yes, v, v), x)
    mean = lambda x: jax.lax.pmean(x.mean(), "devices")         # noqa: E731
    begin, act, look = jax.vmap(env.start), jax.vmap(env.step), jax.vmap(env.observe)
    # each has its own limit on the gradient, so that a judge that's far off doesn't hold the player back
    one = lambda: optax.chain(optax.clip_by_global_norm(1.0), optax.scale_by_adam(eps=1e-5))        # noqa: E731
    optimiser = optax.multi_transform({"player": one(), "judge": one()}, Nets("player", "player", "judge"))

    def new(key):
        a, b = jax.random.split(key)
        return Nets(layers(a, (env.SEES, *PLAYER, 2), 0.01), jp.full(2, jp.log(SPREAD)), layers(b, (env.KNOWS, *JUDGE, 1), 1.0))

    def open_games(key):
        a, b = jax.random.split(mine(key))
        g = begin(jax.random.split(a, games))
        return g._replace(t=jax.random.randint(b, (games,), 0, env.STEPS).astype(g.t.dtype))        # not all over at once

    def play(nets, g, key):
        """ROUND decisions in every game. Games that are over make room for new ones."""
        fresh_key, key = jax.random.split(key)
        fresh = begin(jax.random.split(fresh_key, games))

        def one(g, x):
            i, k = x
            sees, knows = map(clean, look(g))
            mean = net(nets.player, sees)
            action = mean + jp.exp(nets.spread) * jax.random.normal(k, mean.shape)
            g, reward, lost, info = act(g, action)
            over = lost | (g.t >= env.STEPS)
            row = dict(sees=sees, knows=knows, action=action, chance=chance(mean, nets.spread, action), reward=reward * SCALE,
                       lost=lost, over=over, after=clean(look(g)[1]), there=info["there"])
            pick = lambda new, old: jp.where(over.reshape(-1, *[1] * (old.ndim - 1)), jp.roll(new, i, 0), old)     # noqa: E731
            return jax.tree.map(pick, fresh, g), row
        return jax.lax.scan(one, g, (jp.arange(ROUND), jax.random.split(key, ROUND)))

    def worth(nets, rows):
        """How much better every action was than the judge guessed, and what the judge should have guessed (GAE)."""
        guess, after = net(nets.judge, rows["knows"])[..., 0], net(nets.judge, rows["after"])[..., 0]
        # a lost game is worth nothing afterwards, one that only ran out of time would have gone on
        better = rows["reward"] + LATER * after * ~rows["lost"] - guess

        def back(later, x):
            now = x[0] + LATER * BLUR * later * ~x[1]
            return now, now
        gain = jax.lax.scan(back, apart(jp.zeros(games)), (better, rows["over"]), reverse=True)[1]
        return gain, gain + guess, guess

    def loss(nets, d):
        now = chance(net(nets.player, d["sees"]), nets.spread, d["action"])
        ratio = jp.exp(now - d["chance"])
        gain = d["gain"] - mean(d["gain"])
        gain = gain / jp.sqrt(mean(gain ** 2) + 1e-8)
        player = -jp.minimum(ratio * gain, jp.clip(ratio, 1 - CLIP, 1 + CLIP) * gain).mean()
        judge = 0.5 * ((net(nets.judge, d["knows"])[..., 0] - d["aim"]) ** 2).mean()
        # the mean over all devices, so its slope is the same everywhere, too
        return mean(player + judge) - ENTROPY * nets.spread.sum(), mean((ratio - 1) - (now - d["chance"]))

    def learn(nets, state, g, key, rate):
        key, a, b = jax.random.split(key, 3)
        a, b = mine(a), mine(b)
        g, rows = play(nets, g, a)
        gain, aim, guess = worth(nets, rows)
        d = dict(sees=rows["sees"], knows=rows["knows"], action=rows["action"], chance=rows["chance"], gain=gain, aim=aim)
        d = jax.tree.map(lambda v: v.reshape(-1, *v.shape[2:]), d)
        many = ROUND * games // PARTS * PARTS

        def lesson(carry, which):
            nets, state = carry
            (_, moved), slope = jax.value_and_grad(loss, has_aux=True)(nets, jax.tree.map(lambda v: v[which], d))
            change, state = optimiser.update(slope, state, nets)
            return (optax.apply_updates(nets, jax.tree.map(lambda c: -rate * c, change)), state), moved
        orders = jp.concatenate([jax.random.permutation(k, ROUND * games)[:many].reshape(PARTS, -1) for k in jax.random.split(b, PASSES)])
        (nets, state), moved = jax.lax.scan(lesson, (nets, state), orders)
        about = dict(reward=mean(rows["reward"]) / SCALE, on_spot=mean(rows["there"]), lost_a_game=mean(rows["lost"]) * env.STEPS,
                     judge=1 - mean((aim - guess) ** 2) / (mean((aim - mean(aim)) ** 2) + 1e-8), moved=moved.mean(),
                     spread=jp.exp(nets.spread).mean())
        return nets, state, g, key, about

    def sit(nets):
        """The player without trying things, in games it doesn't learn from. Once lost, a game stays lost."""
        many = EXAM // devices
        keys = jax.random.split(jax.random.key(123456), EXAM).reshape(devices, many)
        g = begin(keys[jax.lax.axis_index("devices")])

        def one(carry, _):
            g, lost, far = carry
            g, _, now, info = act(g, net(nets.player, clean(look(g)[0])))
            far = jp.where(lost, far, jp.nan_to_num(info["far"], nan=1.0))
            lost = lost | now
            return (g, lost, far), (~lost & (far < env.THERE))
        (_, lost, far), there = jax.lax.scan(one, apart((g, jp.zeros(many, bool), jp.ones(many))), None, env.STEPS)
        return lost, far, there.T
    sit = split(sit, same, own)

    def exam(nets):
        lost, far, there = map(np.asarray, sit(nets))
        ever = there.any(1)
        first = np.median((np.argmax(there, 1)[ever] + 1) * env.DT) if ever.any() else np.nan
        return dict(there=there[:, -LAST:].all(1).mean(), lost=lost.mean(), off=np.median(far) * 1000, first=first)
    return (new, optimiser, split(open_games, same, own),
            split(learn, (same, same, own, same, same), (same, same, own, same, same)), exam)


def put(path, write):
    """Write a file so that it's either the old one or the new one, never half of it."""
    path = Path(path)
    part = path.with_name(path.name + ".part")
    with open(part, "wb") as f:
        write(f)
        f.flush()
        os.fsync(f.fileno())
    for again in range(20):
        try:
            return os.replace(part, path)
        except PermissionError:         # Windows: somebody is reading it
            time.sleep(0.1)
    os.replace(part, path)


def save_player(path, nets, frames):
    """The player's layers, for player.py."""
    arrays = {f"{n}{i}": np.asarray(v, np.float32) for i, layer in enumerate(nets.player) for n, v in zip("wb", layer)}
    put(path, lambda f: np.savez(f, frames=frames, **arrays))


def main(argv=None, env=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--games", type=int, default=2048, help="at once")
    p.add_argument("--steps", type=float, default=None, help="stop after this many decisions in all games together")
    p.add_argument("--minutes", type=float, default=None, help="stop after this long (30 if --steps isn't given either)")
    p.add_argument("--out", default="runs/push", help="folder for the player, the log and what's needed to go on")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--every", type=float, default=3, help="minutes between exams and saves")
    a = p.parse_args(argv)
    if a.steps is None and a.minutes is None:
        a.minutes = 30
    if env is None:
        import push_env as env
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)

    new, optimiser, open_games, learn, exam = make(env, a.games)
    key, first, games_key = jax.random.split(jax.random.key(a.seed), 3)
    nets = new(first)
    state = optimiser.init(nets)
    steps, seconds = 0, 0.0
    if (out / "training.pkl").exists():
        with open(out / "training.pkl", "rb") as f:
            old = pickle.load(f)
        if [v.shape for v in jax.tree.leaves((nets, state))] != [v.shape for v in old["leaves"]]:
            raise SystemExit(f"{out / 'training.pkl'} is from other nets. Take another --out.")
        nets, state = jax.tree.unflatten(jax.tree.structure((nets, state)), [jp.asarray(v) for v in old["leaves"]])
        key, steps, seconds = jax.random.wrap_key_data(jp.asarray(old["key"])), old["steps"], old["seconds"]
        games_key = jax.random.fold_in(games_key, steps // a.games)
        print(f"Going on after {steps / 1e6:.1f} million decisions, {seconds / 60:.0f} min.", flush=True)
    done = lambda: max(steps / a.steps if a.steps else 0, seconds / 60 / a.minutes if a.minutes else 0)     # noqa: E731
    g, clock, result = open_games(games_key), time.time(), None
    since, steps_then, about, took = seconds, steps, [], []

    def save():
        nonlocal since, steps_then, result
        result = {k: round(float(v), 4) for k, v in exam(nets).items()}
        mean = {k: round(float(np.mean([float(r[k]) for r in about])), 4) for k in about[0]} if about else {}
        speed = (steps - steps_then) / max(seconds - since, 1e-9)
        line = dict(steps=steps, minutes=round(seconds / 60, 2), **result, per_second=round(speed), **mean)
        with open(out / "log.jsonl", "a", encoding="utf8", newline="\n") as f:
            f.write(json.dumps(line) + "\n")
        save_player(out / "player.npz", nets, getattr(env, "FRAMES", 1))
        leaves = [np.asarray(v) for v in jax.tree.leaves((nets, state))]
        put(out / "training.pkl", lambda f: pickle.dump(
            dict(leaves=leaves, key=np.asarray(jax.random.key_data(key)), steps=steps, seconds=seconds), f))
        print(f"{seconds / 60:5.1f} min, {steps / 1e6:6.1f} million decisions ({speed:,.0f}/s): {result['there']:.0%} on the spot, "
              f"{result['lost']:.0%} lost, half within {result['off']:.0f} mm, first there after {result['first']:.1f} s", flush=True)
        since, steps_then = seconds, steps
        about.clear()

    while done() < 1:
        nets, state, g, key, now = learn(nets, state, g, key, RATE * max(1 - done(), 0.02))
        about.append(jax.block_until_ready(now))
        steps += a.games * ROUND
        took.append(time.time() - clock)
        # a computer that slept, or a notebook that hung, doesn't use up --minutes. The first rounds are slow: JAX compiles them
        seconds, clock = seconds + (took[-1] if len(took) < 8 else min(took[-1], 3 * float(np.median(took[-50:])))), time.time()
        if seconds - since >= a.every * 60 and done() < 1:
            save()
            clock = time.time()         # exams don't count as time to learn
    if about or result is None:
        save()
    return result


if __name__ == "__main__":
    main()
