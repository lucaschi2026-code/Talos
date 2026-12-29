"""Makes push_training.ipynb, the notebook for Google Colab, out of the code here. Run it again after changing push_physics.py,
push_env.py or train.py: the notebook has its own copy of them.

    python rl/make_notebook.py
"""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
CELLS = [
    ("text", """# Teach the Talos arm to push a block to a spot

The computer plays thousands of pushing games at once. It gets points for bringing the block closer to the spot, and slowly learns
what works. Nobody tells it how to push.

**What to do**
1. *Runtime > Change runtime type > T4 GPU*, then *Save*.
2. *Runtime > Run all*. Allow it to use your Google Drive when it asks: the player is saved there, in the folder `talos_push`.
3. Watch the line it prints every few minutes: the share of blocks that end up **on the spot** should go up.

If Colab cuts you off, press *Run all* again: it goes on from the last save. When you're done, *Runtime > Disconnect and delete
runtime*, so it doesn't use up your compute units."""),
    ("code", """MINUTES = 30      # how long to train in all. Put it up and run this cell and the training one again to train on
GAMES = 4096      # games at once

import subprocess
print(subprocess.run("nvidia-smi --query-gpu=name --format=csv,noheader", shell=True, capture_output=True, text=True).stdout
      or "NO GPU: Runtime > Change runtime type > T4 GPU")
from google.colab import drive
drive.mount("/content/drive")
OUT = "/content/drive/MyDrive/talos_push"
%pip install -q optax"""),
    ("text", """## The game
How a block slides on the table when the gripper pushes it. Checked against a real physics program (MuJoCo) and your arm's recordings."""),
    ("file", "push_physics.py"),
    ("text", """## The rules
What the player sees, what it may do, and what it gets **points** for: look for `reward` near the end. That's the heart of
reinforcement learning. Everything that isn't known exactly (friction, how late the arm is, how old the picture is) is different in
every game, so that it also works on the real arm."""),
    ("file", "push_env.py"),
    ("text", """## The learning
Two small neural nets: the **player**, which tries things, and the **judge**, which guesses how well a game will go. What goes better
than the judge guessed, the player does more often. This way of learning is called PPO."""),
    ("file", "train.py"),
    ("text", "## Train\nThe first line takes a minute or two."),
    ("code", """import sys
sys.path.insert(0, ".")
import train
result = train.main(["--out", OUT, "--games", str(GAMES), "--minutes", str(MINUTES)])"""),
    ("text", "## How it went"),
    ("code", """import json
import matplotlib.pyplot as plt
log = [json.loads(line) for line in open(OUT + "/log.jsonl")]
minutes = [r["minutes"] for r in log]
fig, (a, b) = plt.subplots(1, 2, figsize=(11, 3.5))
a.plot(minutes, [100 * r["there"] for r in log], marker="o")
a.set(xlabel="minutes", ylabel="% on the spot", ylim=(0, 100), title="Blocks within 10 mm of the spot")
b.plot(minutes, [r["off"] for r in log], marker="o")
b.set(xlabel="minutes", ylabel="mm", ylim=(0, None), title="How far off, usually")
plt.show()"""),
    ("text", "## Watch it play\nGreen: the block. Black: the gripper. Red: the spot."),
    ("code", """import jax
import jax.numpy as jp
import numpy as np
import push_env as E
from matplotlib import animation, patches, transforms
from IPython.display import HTML, display

f = np.load(OUT + "/player.npz")
player = [(jp.asarray(f[f"w{i}"]), jp.asarray(f[f"b{i}"])) for i in range(sum(k.startswith("w") for k in f.files))]

@jax.jit
def watch(key):
    def one(g, _):
        now = E.pose(g.data), E.tip(g.data), g.goal
        return E.step(g, jp.clip(train.net(player, E.observe(g)[0]), -1, 1))[0], now
    g = E.start(key)
    return jax.lax.scan(one, g, None, E.STEPS)[1], g.world.long

games = [jax.tree.map(np.asarray, watch(jax.random.key(1000 + i))) for i in range(6)]
fig, axes = plt.subplots(2, 3, figsize=(10, 7))
drawn = []
for ax, ((block, tip, goal), long) in zip(axes.flat, games):
    ax.set(xlim=(100, 330), ylim=(-230, 100), aspect="equal", xticks=[], yticks=[])
    ax.add_patch(patches.Circle(goal[0] * 1000, 10, color="tab:red", alpha=0.5))
    b = ax.add_patch(patches.Rectangle((-12.5 * long, -12.5), 25 * long, 25, color="limegreen"))
    t = ax.add_patch(patches.Rectangle((-11, -10), 19, 20, color="black"))
    drawn.append((ax, b, t))

def draw(k):
    for (ax, b, t), ((block, tip, goal), long) in zip(drawn, games):
        b.set_transform(transforms.Affine2D().rotate(block[k, 2]).translate(*block[k, :2] * 1000) + ax.transData)
        t.set_transform(transforms.Affine2D().rotate(np.arctan2(tip[k, 1], tip[k, 0])).translate(*tip[k] * 1000) + ax.transData)

film = animation.FuncAnimation(fig, draw, frames=E.STEPS, interval=100)
plt.close(fig)
display(HTML(film.to_jshtml()))"""),
    ("text", "## Take it home\nDownloads `player.npz`. Put it in the `rl` folder on the laptop. It's in your Google Drive too."),
    ("code", """from google.colab import files
files.download(OUT + "/player.npz")"""),
]


def cell(kind, text):
    if kind == "file":
        kind, text = "code", f"%%writefile {text}\n" + (HERE / text).read_text(encoding="utf8").rstrip("\n")
    lines = text.splitlines(keepends=True)
    if kind == "text":
        return dict(cell_type="markdown", metadata={}, source=lines)
    return dict(cell_type="code", metadata={}, source=lines, outputs=[], execution_count=None)


def main():
    book = dict(cells=[cell(*c) for c in CELLS], nbformat=4, nbformat_minor=0,
                metadata=dict(accelerator="GPU", colab=dict(gpuType="T4", provenance=[]),
                              kernelspec=dict(name="python3", display_name="Python 3"), language_info=dict(name="python")))
    (HERE / "push_training.ipynb").write_text(json.dumps(book, indent=1) + "\n", encoding="utf8", newline="\n")
    print("Made push_training.ipynb")


if __name__ == "__main__":
    main()
