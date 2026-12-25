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


def measured(path=TABLE):
    """The table's height as f(xy), from a flat plane through the measurements. Raises NotMeasured."""
    p = places(path)
    if len(p) < ENOUGH:
        raise NotMeasured(f"Measure the table first: aim_test.py --table. It has {len(p)} of at least {ENOUGH} places.")
    a = np.array([[q["x"], q["y"], q["table_mm"]] for q in p])
    m = np.column_stack([a[:, :2] / 100, np.ones(len(a))])
    alone = np.diag(m @ np.linalg.pinv(m, rcond=0.05))
    if np.linalg.matrix_rank(m, tol=0.05 * np.linalg.norm(m, 2)) < 3 or alone.max() > CHECKED:
        raise NotMeasured("The measured places are too much in a line. Measure one more, off to the other side.")
    w = np.linalg.lstsq(m, a[:, 2], rcond=None)[0]
    off = np.abs(m @ w - a[:, 2]) / (1 - alone)         # against the plane through the others
    if off.max() > FITS:
        without = []            # how well the others fit a plane with this one left out: the wrong one leaves a good fit
        for k in range(len(a)):
            mk, zk = np.delete(m, k, 0), np.delete(a[:, 2], k)
            without.append(np.abs(mk @ np.linalg.lstsq(mk, zk, rcond=None)[0] - zk).max())
        where = " or ".join(f"{a[k, 0]:.0f} forward, {abs(a[k, 1]):.0f} {'left' if a[k, 1] >= 0 else 'right'}"
                            for k in np.flatnonzero(np.array(without) <= min(without) + 1))
        raise NotMeasured(f"The table's measurements don't fit together: one is wrong. Measure again at {where} (mm).")
    return lambda xy: np.asarray(xy, float)[..., :2] @ w[:2] / 100 + w[2]
