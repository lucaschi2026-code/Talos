"""Check check_touch.py with a made-up arm. No hardware.

    control\\run.bat ..\\cv\\test_check_touch.py
"""

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_touch import MARKERS, Check, Window, spots  # noqa: E402
from touch_markers import Fingertip  # noqa: E402

fails = 0
tip = Fingertip()
where = spots(json.loads(MARKERS.read_text())["markers"])


def check(ok, what):
    global fails
    print(("  ok   " if ok else "  FAIL ") + what)
    fails += not ok


def pose(x, y, z, lean):
    q = np.array([np.arctan2(y, x), 0.9, 0.6, 0, 0, 0.0])
    for _ in range(150):
        def at(s, e):
            r = np.array([q[0], s, e, np.pi - np.radians(lean) - s - e, 0, 0]); p, _ = tip(r)
            return r, np.array([np.hypot(*p[:2]), p[2]]), p
        r, f, p = at(q[1], q[2])
        err = np.array([np.hypot(x, y), z]) - f
        if np.abs(err).max() < .05:
            r[0] += np.arctan2(y, x) - np.arctan2(p[1], p[0])
            return r
        J = np.column_stack([(at(q[1] + 1e-3, q[2])[1] - f) / 1e-3, (at(q[1], q[2] + 1e-3)[1] - f) / 1e-3])
        q[1:3] += np.clip(np.linalg.solve(J, err), -.2, .2)
    raise SystemExit(f"can't reach {x, y, z, lean}")


table = where[2][4]


def run(shift, play=0.0):
    """Touch every spot 3 times on an arm whose joints read `shift` deg off, and the elbow up to `play` more."""
    c, t, rng = Check(tip, where), 0.0, np.random.default_rng(1)
    for i, lean in enumerate((45, 20, 3)):
        x, y = where[i][2:4]
        for n in range(3):
            x2, y2 = (x, y) if i < 2 else (x - 30 * n, y + 20 * n)
            z = where[i][4] if i < 2 else table @ [x2, y2, 1]
            q = pose(x2, y2, z, lean) + np.radians(shift) + np.radians([0, 0, play * (n - 1), 0, 0, 0])
            for _ in range(12):
                t += .05
                c.update(t, q + rng.normal(0, .0005, 6))
            c.touch()
            up = q - np.radians([0, 12, 0, 0, 0, 0])
            for _ in range(12):
                t += .05
                c.update(t, up)
    return c


def told(c):
    return " | ".join(" ".join(f"{v:+.0f}" for v in c.heights(i)) for i in range(3))


c = run([0] * 6)
check(c.now() is None and "hasn't" in c.verdict(), f"a good arm reads as not shifted ({told(c)})")
c = run([0, -4, 0, 0, 0, 0])
check(c.now() is None and "has shifted" in c.verdict(), f"a shoulder zero 4 deg off reads as shifted ({told(c)})")
c = run([0, 0, -6, 0, 0, 0])
check(c.now() is None and "has shifted" in c.verdict(), f"so does an elbow zero 6 deg off ({told(c)})")
c = run([0] * 6, play=3)
check(c.now() is None and "gives" in c.verdict(), f"an elbow with play reads as giving ({told(c)})")
c, q = Check(tip, where), pose(*where[0][2:5], 45)
for k in range(40):
    c.update(k * .05, q)
check(not c.touches[0], "holding still without pressing Space records nothing")
check(c.touch()[1] and len(c.touches[0]) == 1, "pressing Space does")
check(not c.touch()[1] and len(c.touches[0]) == 1, "holding Space down doesn't record it twice")
c.undo()
check(not c.touches[0], "and Backspace drops it")
for k in range(40, 60):
    c.update(k * .05, q + .01 * k)
check(not c.touch()[1], "a moving arm isn't recorded")
source = Path(__file__).with_name("check_touch.py").read_text()
check(not any(w in source for w in (".write1(", ".write2(", ".torque(", ".hold(", "save_calibration")),
      "nothing in it writes to a servo or the calibration")
w = Window("COM_NONE")
full = run([0] * 6)
w.check.touches = full.touches
w.connect()
waiting = w.big.cget("text")
w.say(max((s[1] for s in where), key=len) + ". Tip on the table, then press Space.")
w.rows.config(text=w.table())
w.root.update()
check("Waiting" in waiting, "with no arm plugged in, the window waits")
need = w.big.winfo_reqheight() + w.rows.winfo_reqheight() + w.live.winfo_reqheight() + 60
check(need <= 560 and w.big.winfo_reqwidth() <= 1000 and w.live.winfo_reqwidth() <= 1000 and w.rows.winfo_reqwidth() <= 1000, f"everything fits in the window ({need} of 560)")
w.root.destroy()
print("All good." if not fails else f"{fails} failed")
sys.exit(bool(fails))
