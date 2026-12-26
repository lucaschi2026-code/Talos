"""Check touch_markers.py with a made-up arm. No hardware, no window.

    control\\run.bat ..\\cv\\test_touch_markers.py
"""

import json
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from touch_markers import EXPECTED, Capture, Fingertip  # noqa: E402

fails = []


def check(ok, what):
    print(("  ok   " if ok else "  FAIL ") + what)
    if not ok:
        fails.append(what)


tip = Fingertip()


def pose(x, y, z, lean):
    """Joint angles whose touching edge has its middle at (x, y, z) mm, gripper leaning `lean` deg outwards."""
    q = np.array([np.arctan2(y, x), 0.9, 0.6, 0, 0, 0.0])
    for _ in range(80):
        q[3] = np.pi - np.radians(lean) - q[1] - q[2]
        p, _ = tip(q)
        err = np.array([np.hypot(x, y) - np.hypot(*p[:2]), z - p[2]])
        if np.abs(err).max() < 0.02:
            break
        J = np.zeros((2, 2))
        for k in (1, 2):
            q2 = q.copy()
            q2[k] += 1e-3
            q2[3] = np.pi - np.radians(lean) - q2[1] - q2[2]
            p2, _ = tip(q2)
            J[:, k - 1] = [(np.hypot(*p2[:2]) - np.hypot(*p[:2])) / 1e-3, (p2[2] - p[2]) / 1e-3]
        q[1:3] += np.clip(np.linalg.solve(J, err), -0.2, 0.2)
    else:
        raise SystemExit(f"The test's own arm can't reach ({x}, {y}, {z}) leaning {lean} deg.")
    low, high = np.radians([[-62, -2, -98], [98, 98, 93]])       # control/CALIBRATION.md
    if np.any(q[1:4] < low) or np.any(q[1:4] > high):
        raise SystemExit(f"({x}, {y}, {z}) leaning {lean} deg is outside the joint limits: {np.degrees(q).round()}")
    q[0] += np.arctan2(y, x) - np.arctan2(p[1], p[0])
    return q


rng = np.random.default_rng(1)
clock = [0.0]


def hold(cap, q, seconds, shake=0.0005):
    events = []
    for _ in range(int(seconds / 0.05)):
        clock[0] += 0.05
        msg, ev = cap.update(clock[0], q + rng.normal(0, shake, 6))
        if ev:
            events.append(ev)
    return events, msg


LEAN = {0: 50, 1: 50, 2: 15, 3: 15}
cap = Capture(tip)
truth = {i: (x + 6, y - 5) for i, (x, y) in EXPECTED.items()}        # stuck down a bit off
for round_ in range(2):
    for i, (x, y) in truth.items():
        up, down = pose(x, y, 60, max(LEAN[i], 30)), pose(x, y, 2, LEAN[i])
        hold(cap, up, 0.5)
        ev, _ = hold(cap, down, 4)
        if ev != ["saved"]:
            check(False, f"marker {i}, round {round_ + 1}: one long hold gives one touch, got {ev}")
check(cap.done(), "two rounds of touches finish all four")
err = max(np.hypot(*(cap.result(i)[:2] - truth[i])) for i in truth)
check(err < 0.5, f"each centre comes back where it was touched (worst {err:.2f} mm)")

with tempfile.TemporaryDirectory() as tmp:
    out = Path(tmp) / "m.json"
    cap.save(out)
    saved = json.loads(out.read_text())
    check(set(saved["markers"]) == {"0", "1", "2", "3"} and saved["size_mm"] == 48.0, "the file has all four, 48 mm")
    redo = Capture(tip, {3: EXPECTED[3]})
    for _ in range(2):
        hold(redo, pose(60, -240, 60, 30), 0.5)
        hold(redo, pose(60, -240, 2, 15), 3)
    check(redo.done(), "redoing marker 3 alone finishes")
    out.write_text(json.dumps({**json.loads(out.read_text()), "ruler_mm": {"0-1": 344}}))
    redo.save(out)
    check(json.loads(out.read_text())["ruler_mm"] == {"0-1": 344}, "touching again keeps the tape measurements")
    again = json.loads(out.read_text())["markers"]
    check(all(again[i] == saved["markers"][i] for i in "012") and abs(again["3"]["centre_mm"][0] - 60) < 0.5,
          "redoing marker 3 changes only marker 3")

x, y = EXPECTED[0]
cap = Capture(tip)
check(hold(cap, pose(x, y, 2, 50), 3, shake=0.02)[0] == [], "a shaking hand isn't recorded")
q = pose(x, y, 2, 50)
q[5] = 0.5
check(hold(Capture(tip), q, 3)[0] == [], "an open jaw isn't recorded")
check(hold(Capture(tip), pose(200, 150, 2, 20), 3)[0] == [], "resting on the table away from a marker isn't recorded")
check(hold(Capture(tip, {0: (220, 0)}), pose(220, 0, 2, 3), 3)[0] == [], "a gripper straight down isn't recorded")
cap = Capture(tip)
for dx in (0, 12):
    hold(cap, pose(x, y, 60, 50), 0.5)
    hold(cap, pose(x + dx, y, 2, 50), 3)
check(len(cap.touches[0]) == 2 and cap.result(0) is None, "two touches 12 mm apart don't count as done")
hold(cap, pose(x, y, 60, 50), 0.5)
hold(cap, pose(x + 1, y, 2, 50), 3)
r = cap.result(0)
check(r is not None and abs(r[0] - (x + 0.5)) < 0.6, "a third touch settles it, ignoring the odd one out")

# The base clamped back turned: every marker shifts, the front ones by 75 mm
for turn in (-12.5, 12.5):
    c, s = np.cos(np.radians(turn)), np.sin(np.radians(turn))
    cap, turned = Capture(tip), {i: (c * x - s * y, s * x + c * y) for i, (x, y) in EXPECTED.items()}
    for i, (x, y) in list(turned.items()) * 2:
        hold(cap, pose(x, y, 60, max(LEAN[i], 30)), 0.5)
        hold(cap, pose(x, y, 2, LEAN[i]), 2)
    check(cap.done() and max(np.hypot(*(cap.result(i)[:2] - turned[i])) for i in turned) < 0.5,
          f"base turned {turn:+.1f} deg: still finds all four, each as the right marker")
ev, msg = hold(Capture(tip), pose(330, 0, 2, 50), 3)
check(not ev and "should be" in msg, "touching between the markers doesn't count, and it says why")

sys.exit(f"{len(fails)} failed" if fails else 0)
