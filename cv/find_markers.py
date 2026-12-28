"""Find the ArUco markers in a picture, and turn pixels into the arm's millimetres on the table.

cv/markers.json holds where the arm touched each marker (good to several mm) and, in `ruler_mm`, the
distances between their middles by tape measure (good to a mm or two). The tape gives the layout its
shape; the touches only say where that shape sits from the arm, so their errors mostly average out.
Each marker is also a flat square of a known size, which the fit to the picture uses too. If a
marker has moved, the picture and the layout disagree, and `Table.offsets` shows it.
"""

import json
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

MARKERS = Path(__file__).resolve().parent / "markers.json"
PIXEL_SD = 0.5          # px: how well a corner is found
TOUCH_SD = 4.0          # mm: how well a touch finds a marker's centre
RULER_SD = 1.5          # mm: how well the tape measure does
# A marker's corners in the order ArUco gives them, with its top pointing forward (+x) and left +y
SQUARE = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) / 2


@dataclass
class Table:
    to_pixel: np.ndarray    # 3x3: arm mm on the table -> pixels
    offsets: dict           # {id: mm between where it should be and where the picture and the others put it}
    error_px: float         # how far the corners are from the fit, typical

    def pixel(self, points_mm):
        return cv2.perspectiveTransform(np.float64(points_mm).reshape(-1, 1, 2), self.to_pixel).reshape(-1, 2)

    def mm(self, points_px):
        """(x forward, y left) on the table. An object's top looks further from the camera than it is."""
        return cv2.perspectiveTransform(np.float64(points_px).reshape(-1, 1, 2),
                                        np.linalg.inv(self.to_pixel)).reshape(-1, 2)


def layout_from_ruler(touched, distances):
    """The markers' centres: shape from `distances` ({"0-1": mm}), placed to match `touched` ({id: xy}) best."""
    ids = sorted(touched)
    t = np.array([touched[i] for i in ids], float)
    pairs = [tuple(ids.index(int(k)) for k in name.split("-")) for name in distances]
    if len(pairs) < 2 * len(ids) - 3:
        raise SystemExit(f"{len(ids)} markers need at least {2 * len(ids) - 3} distances between them.")
    want, p = np.array(list(distances.values()), float), t.copy()
    for _ in range(50):         # Gauss-Newton; the touches count almost nothing, they just hold it in place
        r, J = [], []
        for (a, b), d in zip(pairs, want):
            gap = p[a] - p[b]
            row = np.zeros(p.size)
            row[2 * a:2 * a + 2], row[2 * b:2 * b + 2] = gap / np.hypot(*gap), -gap / np.hypot(*gap)
            r.append(np.hypot(*gap) - d)
            J.append(row)
        r, J = np.append(r, (p - t).ravel() * 1e-3), np.vstack([J, np.eye(p.size) * 1e-3])
        step = np.linalg.lstsq(J, -r, rcond=None)[0].reshape(-1, 2)
        p += step
        if np.abs(step).max() < 1e-6:
            break
    a, b = p - p.mean(axis=0), t - t.mean(axis=0)       # then slide and turn it onto the touches
    turn = np.arctan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    c, s = np.cos(turn), np.sin(turn)
    p = a @ np.array([[c, s], [-s, c]]) + t.mean(axis=0)
    return dict(zip(ids, p))


class MarkerFinder:
    def __init__(self, path=MARKERS):
        if not path.exists():
            raise SystemExit(f"No {path.name} yet: run touch_markers.py first.")
        data = json.loads(path.read_text())
        self.size = data["size_mm"]
        self.centres = {int(i): np.array(m["centre_mm"][:2]) for i, m in data["markers"].items()}
        self.touched, self.sd = self.centres, TOUCH_SD
        if data.get("ruler_mm"):
            self.centres, self.sd = layout_from_ruler(self.touched, data["ruler_mm"]), RULER_SD
        settings = cv2.aruco.DetectorParameters()
        settings.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, data["dictionary"])), settings)

    def detect(self, picture):
        """{id: its 4 corners in pixels}, for our markers only."""
        grey = cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY) if picture.ndim == 3 else picture
        corners, ids, _ = self.detector.detectMarkers(grey)
        if ids is None:
            return {}
        return {int(i): c.reshape(4, 2).astype(float) for i, c in zip(np.ravel(ids), corners)
                if int(i) in self.centres}

    def corners_mm(self, centre, angle):
        c, s = np.cos(angle), np.sin(angle)
        return centre + self.size * SQUARE @ np.array([[c, s], [-s, c]])

    def fit(self, found):
        """A Table from the markers found, or None with fewer than 3 (or a picture that doesn't make sense)."""
        ids = sorted(found)
        if len(ids) < 3:
            return None
        whole = self._solve(found, ids)
        if whole is None:
            return None
        # Each marker is checked with its own position left out. Otherwise one wrong one pulls the whole
        # fit towards itself, and the error gets shared out until none of the four looks bad.
        offsets = {}
        for i in ids:
            rest = self._solve(found, ids, ignore=i)
            offsets[i] = float(np.hypot(*(rest[1][ids.index(i)] - self.centres[i]))) if rest else float("inf")
        return Table(whole[0], offsets, whole[2])

    def _solve(self, found, ids, ignore=None):
        """(arm mm -> pixel matrix, centres in mm, typical corner error in px), or None."""
        seen = np.vstack([found[i] for i in ids])
        touched = np.array([self.centres[i] for i in ids])
        guess = np.vstack([self.corners_mm(c, 0) for c in touched])
        weight = np.array([[0.0 if i == ignore else 1 / self.sd] for i in ids])
        H, _ = cv2.findHomography(guess, seen)
        if H is None:
            return None
        # Work in units near 1, or the solver struggles: decimetres on the table, thousands of pixels
        table, image = np.diag([100, 100, 1.0]), np.diag([1000, 1000, 1.0])
        H = np.linalg.inv(image) @ H @ table
        p = np.concatenate([(H / H[2, 2]).ravel()[:8], (touched / 100).ravel(), np.zeros(len(ids))])

        def parts(p):
            return np.append(p[:8], 1).reshape(3, 3), p[8:8 + 2 * len(ids)].reshape(-1, 2) * 100, p[-len(ids):]

        def misfits(p):
            """For every row of p at once."""
            n, (x, y) = len(p), self.size * SQUARE.T
            h = np.column_stack([p[:, :8], np.ones(n)]).reshape(n, 3, 3)
            centres, angles = p[:, 8:8 + 2 * len(ids)].reshape(n, -1, 2) * 100, p[:, -len(ids):, None]
            c, s = np.cos(angles), np.sin(angles)
            flat = [(centres[:, :, :1] + x * c - y * s) / 100, (centres[:, :, 1:] + x * s + y * c) / 100]
            pts = np.stack([v.reshape(n, -1) for v in flat] + [np.ones((n, 4 * len(ids)))], axis=2)
            q = pts @ h.transpose(0, 2, 1)
            pixels = 1000 * q[:, :, :2] / q[:, :, 2:]
            return np.hstack([((pixels - seen) / PIXEL_SD).reshape(n, -1), ((centres - touched) * weight).reshape(n, -1)])

        def misfit(p):
            return misfits(p[None])[0]

        r, damp = misfit(p), 1e-3       # Levenberg-Marquardt
        for _ in range(60):
            J = ((misfits(p + np.eye(len(p)) * 1e-6) - r) / 1e-6).T
            A = J.T @ J
            new = p - np.linalg.solve(A + damp * np.diag(np.diag(A)), J.T @ r)
            r_new = misfit(new)
            if np.isfinite(r_new).all() and r_new @ r_new < r @ r:
                small = r @ r - r_new @ r_new < 1e-6 * (r @ r)
                p, r, damp = new, r_new, damp / 5
                if small:
                    break
            else:
                damp *= 10
                if damp > 1e8:
                    break
        h, centres, _ = parts(p)
        n = 8 * len(ids)
        return image @ h @ np.linalg.inv(table), centres, float(np.sqrt(np.mean(r[:n] ** 2)) * PIXEL_SD)
