"""Where the table really is, with the motors holding the arm up: measured by ruler, without touching anything.

aim_test.py --table hovers over a few places and asks for the ruler's number at each. What's kept is the
height the joints would read with the fingertip on the table there. pick.py won't grab without it.
"""

import json
from datetime import datetime, timedelta
from pathlib import Path

import numpy as np

TABLE = Path(__file__).resolve().with_name("table.json")
PLACES = 5              # to measure
ENOUGH = 4              # needed to grab, if they're spread well
APART = 50.0            # mm between two places
CHECKED = 0.9           # how far one place alone may decide the tilt (1 = nothing else checks it)
FITS = 8.0              # mm: the most a place may differ from what the others say it should be
TILT_MOST = 7.0         # mm in 100 mm (4 deg): no table is tilted more than that, so it must be a wrong number
SAG_FITS = 6.5          # mm: the same if it's sag that explains them, since nearly anything can look a bit like sag
SAG_MOST = 7.0          # mm more sag from 0 to 100 mm of reach, and 4 times that to 200: measured 4
SAME_TIME = timedelta(hours=2)      # older ones are dropped: the arm or its clamp may have changed since
ODD = 30.0              # mm: a ruler number this far from what the joints say is probably a typo


class NotMeasured(Exception):
    """The message says what's missing, for the screen."""


def places(path=TABLE):
    return json.loads(Path(path).read_text())["places"] if Path(path).exists() else []


def add(xy, joints_mm, ruler_mm, path=TABLE):
    """Keep one measurement; a new one replaces any close by, and any from another time. Returns how many there are."""
    now = datetime.now()
    kept = [p for p in places(path) if np.hypot(p["x"] - xy[0], p["y"] - xy[1]) >= APART
            and now - datetime.fromisoformat(p["time"]) < SAME_TIME]
    kept.append(dict(x=round(float(xy[0]), 1), y=round(float(xy[1]), 1), joints_mm=round(float(joints_mm), 1),
                     ruler_mm=float(ruler_mm), table_mm=round(float(joints_mm - ruler_mm), 1),
                     time=now.isoformat(timespec="seconds")))
    Path(path).write_text(json.dumps(dict(
        about="aim_test.py --table: table_mm is what the joints would read with the fingertip on the table there, "
              "motors on. Delete this file and measure again after changing anything on the arm or its clamp",
        places=kept), indent=2) + "\n")
    return len(kept)


def tilted(xy):
    """A flat table that isn't quite level."""
    xy = np.asarray(xy, float)
    return np.stack([xy[..., 0] / 100, xy[..., 1] / 100, np.ones(xy.shape[:-1])], -1)


def sagging(nearest):
    """A level table, and an arm that sags with the square of its reach (2026-12-25: -5 mm at 160, 0 at 200, 14 to 19
    at 280). Closer in than was measured it's flat: never guessed lower, since that way is the table."""
    def shape(xy):
        xy = np.asarray(xy, float)
        return np.stack([np.maximum(np.hypot(xy[..., 0], xy[..., 1]), nearest) ** 2 / 1e4, np.ones(xy.shape[:-1])], -1)
    return shape


def misses(m, z):
    """How far each measurement is from what the others say it should be."""
    return np.abs(m @ np.linalg.lstsq(m, z, rcond=None)[0] - z) / (1 - np.diag(m @ np.linalg.pinv(m, rcond=0.05)))


def measured(path=TABLE):
    """The table's height as f(xy), from whichever explains the measurements best: a tilt, or sag. Raises NotMeasured."""
    p = places(path)
    if len(p) < ENOUGH:
        raise NotMeasured(f"Measure the table first: aim_test.py --table. It has {len(p)} of at least {ENOUGH} places.")
    at, z = np.array([[q["x"], q["y"]] for q in p]), np.array([q["table_mm"] for q in p])
    m = tilted(at)
    if np.linalg.matrix_rank(m, tol=0.05 * np.linalg.norm(m, 2)) < 3 \
            or np.diag(m @ np.linalg.pinv(m, rcond=0.05)).max() > CHECKED:
        raise NotMeasured("The measured places are too much in a line. Measure one more, off to the other side.")
    shapes = [tilted]
    sag = sagging(np.hypot(*at.T).min())
    s = sag(at)
    if np.ptp(s[:, 0]) > 1.5 and np.diag(s @ np.linalg.pinv(s)).max() < CHECKED \
            and 0 < np.linalg.lstsq(s, z, rcond=None)[0][0] < SAG_MOST and misses(s, z).max() < SAG_FITS:
        shapes.append(sag)          # near and far, with no place that nothing else checks
    shape = min(shapes, key=lambda f: misses(f(at), z).max())
    w = np.linalg.lstsq(shape(at), z, rcond=None)[0]
    if misses(shape(at), z).max() > FITS or shape is tilted and np.hypot(*w[:2]) > TILT_MOST:
        without = []            # how well the others fit with this one left out: the wrong one leaves a good fit
        for k in range(len(at)):
            mk, zk = np.delete(m, k, 0), np.delete(z, k)
            without.append(np.abs(mk @ np.linalg.lstsq(mk, zk, rcond=None)[0] - zk).max())
        where = " or ".join(f"{at[k, 0]:.0f} forward, {abs(at[k, 1]):.0f} {'left' if at[k, 1] >= 0 else 'right'}"
                            for k in np.flatnonzero(np.array(without) <= min(without) + 1))
        raise NotMeasured(f"The table's measurements don't fit together: one is wrong. Measure again at {where} (mm).")

    def height(xy):
        return shape(np.asarray(xy, float)[..., :2]) @ w
    height.out = float(np.hypot(*at.T).max())       # mm of reach: further out than this it's a guess
    return height
