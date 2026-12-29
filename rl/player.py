"""The trained player, with only numpy: for the real arm and for push_check.py. Must see exactly what push_env.py's frame() and
still() gave it while it learned; test_player.py compares them.

    p = Player("player.npz")
    p.start()
    action = p(tip, seen, told, goal, age, long)        # ten times a second

Metres and rad in the arm's frame. tip: where the fingertips are, as the camera places things. seen: the block's (x, y, turn) when it
was last seen, and age how many s ago that was. told: where the fingertips were last told to go. long: 1 for a cube, 2 for a bar.
action: how fast to go forward and left, -1 to 1 (times push_env.SPEED).
"""

import numpy as np


class Player:
    def __init__(self, path):
        f = np.load(path)
        self.layers = [(f[f"w{i}"], f[f"b{i}"]) for i in range(sum(k.startswith("w") for k in f.files))]
        self.many = int(f["frames"])
        self.start()

    def start(self):
        self.frames, self.last = None, np.zeros(2)

    @staticmethod
    def frame(tip, seen, goal, long):
        d, turn = goal - seen[:2], seen[2]
        return np.array([*(tip - seen[:2]) * 10, *d * 10, *(goal - tip) * 5, np.cos(4 * turn), np.sin(4 * turn),
                         (long - 1) * np.cos(2 * turn), (long - 1) * np.sin(2 * turn), np.linalg.norm(d) * 10])

    def __call__(self, tip, seen, told, goal, age, long):
        tip, seen, told, goal = (np.asarray(v, float) for v in (tip, seen, told, goal))
        now = self.frame(tip, seen, goal, long)
        self.frames = np.tile(now, (self.many, 1)) if self.frames is None else np.vstack([now, self.frames[:-1]])
        way = np.arctan2(tip[1], tip[0])
        still = [*(tip * 5), *(seen[:2] * 5), *(told - tip) * 20, *self.last, min(age, 2.0), long - 1,
                 np.cos(way), np.sin(way), np.linalg.norm(tip) * 5, np.linalg.norm(tip - seen[:2]) * 10]
        x = np.concatenate([self.frames.ravel(), still])
        for w, b in self.layers[:-1]:
            x = x @ w + b
            x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))          # elu
        w, b = self.layers[-1]
        self.last = np.clip(x @ w + b, -1, 1)
        return self.last
