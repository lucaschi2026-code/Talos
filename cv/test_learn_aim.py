"""Checks for learn_aim.py: it finds a gripper drawn a known distance from where the joints say. Run: python cv/test_learn_aim.py"""

import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from learn_aim import Gripper, curve, sideways, slide  # noqa: E402
from reach import Reach  # noqa: E402

CAMERA = np.array([190.0, -247.0, 534.0])


class Table:
    """A camera that sees the table straight, 2 px to the mm."""

    @staticmethod
    def pixel(points):
        return np.asarray(points, float) * (2, -2) + (100, 700)


fails, gripper, reach, rng = 0, Gripper(), Reach(), np.random.default_rng(1)
# joints as they were at real grabs, 2026-12-27, deg
for joints, off in (([10.5, 29.9, 72.3, 78.0, 0.2, 18.1], (-14, -2)),
                    ([-34.1, 30.8, 70.9, 78.8, 65.9, 19.0], (-9, 8)),
                    ([-32.5, 59.6, 20.4, 91.8, 72.9, 22.9], (-3, 2)),
                    ([-17.7, 55.7, 28.1, 91.8, 27.6, 23.9], (0, 0))):
    angles = np.radians(joints)
    tip, shapes = reach.tip(angles)[0], list(gripper.triangles(angles))
    picture = np.full((1500, 1000, 3), 160, np.uint8)
    picture[gripper.draw(shapes, off, 0.0, Table, CAMERA, np.zeros(2), picture.shape[:2]) > 0] = 30
    cv2.randn(noise := np.zeros(picture.shape, np.int16), 0, 12)
    found, fits = slide(gripper, shapes, np.clip(picture + noise, 0, 255).astype(np.uint8), tip[:2], 0.0, Table, CAMERA)
    ok = np.abs(found - off).max() <= 1.5 and fits > 0.6
    fails += not ok
    print(f"  {'ok  ' if ok else 'FAIL'} {off} mm off at {tip[:2].round().astype(int).tolist()}: found {found.astype(int).tolist()}, fits {fits:.2f}")
seen = rng.uniform(165, 300, 30)
at, out = curve(seen, 17 - 0.11 * (seen - 165) + rng.normal(0, 1, 30))
ok = at[0] == 160 and at[-1] == 300 and np.abs(out - (17 - 0.11 * (at - 165))).max() < 2.5
fails += not ok
print(f"  {'ok  ' if ok else 'FAIL'} the curve through 30 grabs, 1 mm of noise on each: {out.round(1).tolist()}")
ways = rng.uniform(-45, 30, 30)
ends, by = sideways(ways, -0.5 - 0.07 * ways + rng.normal(0, 1, 30))
ok = np.abs(by - (-0.5 - 0.07 * ends)).max() < 1.5
fails += not ok
print(f"  {'ok  ' if ok else 'FAIL'} the line to the side: {by.round(1).tolist()} mm at {ends.round().tolist()} deg")
print("\nAll good." if not fails else f"\n{fails} FAILED")
sys.exit(bool(fails))
