"""Find where the 4 ArUco markers are, by touching each one with the gripper tip.

    control\\run.bat ..\\cv\\touch_markers.py             # all four
    control\\run.bat ..\\cv\\touch_markers.py --only 3    # redo one, keep the rest

The motors stay OFF: you hold the arm and move it by hand. For each marker, in any order:
  1. Close the jaw and lean the gripper a little, so one edge of the fingertip touches the paper.
  2. Put the middle of that edge on the middle of the marker, and hold still until it beeps.
  3. Lift the arm, and go to the next one. Each marker needs two touches that agree.

Only reads the servos; never moves one. Saves cv/markers.json: each marker's centre in the arm's
frame, in mm (x forward, y to the arm's left, z up, from the pan axis at table height).
"""

import argparse
import json
import sys
import tkinter as tk
from collections import deque
from datetime import date
from itertools import combinations
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "control"))
from bus import TORQUE, BusError  # noqa: E402
from joints import NAMES, SIM_MODEL, ArmBus, load_calibration, to_rad  # noqa: E402

OUT = HERE / "markers.json"
DICTIONARY = "DICT_4X4_50"
SIZE = 48.0             # mm: black square as printed (96 % scale; the tape measurements agree)
# Where they were stuck down by ruler, mm from the pan axis. Only used to tell which one is touched.
EXPECTED = {0: (296, 180), 1: (296, -180), 2: (50, 250), 3: (50, -250)}
PLACES = {0: "front left", 1: "front right", 2: "left side", 3: "right side"}

# mm: a touch this close to a marker's expected spot is that marker. Wide, since clamping the base
# turned by 12 deg shifts the front ones 75 mm; still under half the 243 mm between the closest two
NEAR = 95
HEIGHT = (-15, 20)      # mm: how far off table height a touch may read (calibration error, bent table)
LIFTED = 35             # mm: the tip must rise this far before the next touch counts
STILL_FOR = 1.2         # s
STILL = np.radians(0.6)  # no joint may move more than this while holding still
LEAN_MIN = 8            # deg off straight down: less, and it's not clear which edge touches
JAW_MAX = np.radians(15)
AGREE = 5.0             # mm between two touches of one marker


class Fingertip:
    """Where the gripper touches the table, from the shapes of the finger and the jaw."""

    def __init__(self, path=SIM_MODEL):
        self.m = mujoco.MjModel.from_xml_path(str(path))
        self.d = mujoco.MjData(self.m)
        self.adr = [self.m.joint(n).qposadr[0] for n in NAMES]
        self.gripper = self.m.body("gripper_link").id
        self.parts = []
        for g in range(self.m.ngeom):
            if self.m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            mesh = self.m.geom_dataid[g]
            if self.m.mesh(mesh).name in ("gripper_link__shell", "moving_jaw__graphite"):
                start = self.m.mesh_vertadr[mesh]
                self.parts.append((g, self.m.mesh_vert[start:start + self.m.mesh_vertnum[mesh]].copy()))
        if len(self.parts) != 2:
            raise SystemExit("The sim model's finger and jaw shapes weren't found: was sim/model rebuilt?")

    def ends(self, angles):
        """How high the lowest point of each finger is, mm. Leaning, one can be well above the other."""
        self.d.qpos[:] = 0
        self.d.qpos[self.adr] = angles
        mujoco.mj_kinematics(self.m, self.d)
        return [float((p @ self.d.geom_xmat[g].reshape(3, 3)[2]).min() + self.d.geom_xpos[g][2]) * 1000 for g, p in self.parts]

    def hides(self, angles, camera, points):
        """Is the arm between the camera and any of these points? All in mm. Its base doesn't count, nor do its cables."""
        self.d.qpos[:] = 0
        self.d.qpos[self.adr] = angles
        mujoco.mj_forward(self.m, self.d)
        camera, hit = np.asarray(camera, float) / 1000, np.zeros(1, np.int32)
        for p in points:
            ray = np.asarray(p, float) / 1000 - camera
            far = np.linalg.norm(ray)
            if 0 <= mujoco.mj_ray(self.m, self.d, camera, ray / far, None, 0, -1, hit) < far - 0.002:
                return True
        return False

    def __call__(self, angles):
        """(middle of the lowest edge in mm, lean from straight down in degrees)."""
        self.d.qpos[:] = 0
        self.d.qpos[self.adr] = angles
        mujoco.mj_kinematics(self.m, self.d)
        shapes = [(p, self.d.geom_xmat[g].reshape(3, 3), self.d.geom_xpos[g]) for g, p in self.parts]
        up = [p @ R[2] + at[2] for p, R, at in shapes]          # the heights first: only the lowest points matter
        lowest = min(z.min() for z in up)
        low = np.vstack([p[z < lowest + 0.001] @ R.T + at for z, (p, R, at) in zip(up, shapes)]) * 1000
        # The middle of the edge, not the mean: the mesh has more points at some places than others
        centre = low[:, :2].mean(axis=0)
        axis = np.linalg.svd(low[:, :2] - centre)[2][0] if len(low) > 1 else np.array([1.0, 0.0])
        along = (low[:, :2] - centre) @ axis
        mid = centre + axis * (along.min() + along.max()) / 2
        down = -self.d.xmat[self.gripper].reshape(3, 3)[2, 0]
        return np.array([*mid, lowest * 1000]), np.degrees(np.arccos(np.clip(down, -1, 1)))


class Capture:
    """Turns a stream of joint angles into touches. No hardware here, so it can be tested."""

    def __init__(self, tip, expected=EXPECTED):
        self.tip, self.expected = tip, expected
        self.touches = {i: [] for i in expected}
        self.recent = deque()
        self.armed = True

    def result(self, marker):
        """The mean of the two closest touches, if they agree. Otherwise None."""
        pairs = list(combinations(self.touches[marker], 2))
        if not pairs:
            return None
        a, b = min(pairs, key=lambda p: np.linalg.norm(p[0][:2] - p[1][:2]))
        return (a + b) / 2 if np.linalg.norm(a[:2] - b[:2]) <= AGREE else None

    def done(self):
        return all(self.result(i) is not None for i in self.expected)

    def update(self, t, angles):
        """Returns (message, event): event is 'saved', 'refused' or None."""
        self.recent.append((t, np.asarray(angles)))
        while len(self.recent) > 2 and self.recent[1][0] <= t - STILL_FOR:
            self.recent.popleft()
        point, lean = self.tip(angles)
        if not self.armed:
            if point[2] > LIFTED:
                self.armed = True
            else:
                return "Got it. Lift the arm.", None
        near = min(self.expected, key=lambda i: np.hypot(*(point[:2] - self.expected[i])))
        off = np.hypot(*(point[:2] - self.expected[near]))
        if point[2] > HEIGHT[1]:
            if off <= NEAR and point[2] < LIFTED:
                return f"Marker {near}: the tip reads {point[2]:.0f} mm up. Lower it onto the paper.", None
            return "Touch the next marker.", None
        if off > NEAR:
            return f"This reads {off / 10:.0f} cm from where marker {near} should be.", None
        if angles[NAMES.index("gripper")] > JAW_MAX:
            return "Close the jaw.", None
        if lean < LEAN_MIN:
            return "Lean the gripper a little more.", None
        a = np.array([q for _, q in self.recent])
        if t - self.recent[0][0] < STILL_FOR or np.ptp(a, axis=0).max() > STILL:
            return f"Marker {near}: middle of the edge on the middle, hold still...", None
        self.armed = False
        point, _ = self.tip(np.median(a, axis=0))
        if point[2] < HEIGHT[0]:
            return f"That reads {point[2]:.0f} mm, below the table. Lift and try again.", "refused"
        self.touches[near].append(point)
        return "Got it. Lift the arm.", "saved"

    def save(self, path=OUT):
        # Redoing some of them keeps the others as they were
        old = json.loads(path.read_text()) if path.exists() else {}
        markers = old.get("markers", {})
        for i in self.expected:
            p = self.result(i)
            markers[str(i)] = dict(place=PLACES[i], centre_mm=[round(float(v), 1) for v in p],
                                   touches_mm=[[round(float(v), 1) for v in q] for q in self.touches[i]])
        path.write_text(json.dumps(dict(
            dictionary=DICTIONARY, size_mm=SIZE, date=date.today().isoformat(),
            frame="arm: x forward, y to the arm's left, z up; mm from the pan axis at table height",
            # Between the middles, by tape measure. Written by hand; still true until a marker is moved
            ruler_mm=old.get("ruler_mm", {}),
            markers=dict(sorted(markers.items()))), indent=2) + "\n")


def beep(event):
    import winsound
    if event == "refused":
        winsound.Beep(300, 400)
    elif event == "saved":
        winsound.Beep(1200, 150)
    elif event == "done":
        for f in (900, 1200, 1600):
            winsound.Beep(f, 150)


class Window:
    def __init__(self, port, only=None):
        self.port, self.bus, self.cal = port, None, load_calibration()
        self.capture = Capture(Fingertip(), {i: EXPECTED[i] for i in only or EXPECTED})
        self.root = tk.Tk()
        self.root.title("Talos: touch the markers")
        self.root.geometry("1000x560")
        self.root.configure(bg="white")
        self.big = tk.Label(self.root, font=("Segoe UI", 30, "bold"), bg="white", wraplength=950, height=3)
        self.big.pack(pady=(20, 10))
        self.rows = tk.Label(self.root, font=("Consolas", 18), bg="white", justify="left")
        self.rows.pack()
        self.live = tk.Label(self.root, font=("Segoe UI", 13), bg="white", fg="gray")
        self.live.pack(side="bottom", pady=12)
        self.finished = False

    def say(self, text, colour="black"):
        self.big.config(text=text, fg=colour)

    def connect(self):
        """True once the arm answers with its motors off."""
        ids = [self.cal["joints"][n]["id"] for n in NAMES]
        try:
            if self.bus is None:
                self.bus = ArmBus(self.port)
            self.bus.require(ids)
            if any(self.bus.read1(sid, TORQUE) for sid in ids):
                self.say("The motors are on. Open the drive window, hold the arm, press T, then Esc.", "firebrick")
                self.drop()
                return False
            return True
        except (BusError, OSError):
            self.drop()
            self.say("Waiting for the arm. Close the drive window: hold the arm, press T, then Esc. "
                     "If it's closed, check the 12 V plug.", "firebrick")
            return False

    def drop(self):
        if self.bus is not None:
            self.bus.close()
            self.bus = None

    def table(self):
        rows = []
        for i in self.capture.expected:
            p, n = self.capture.result(i), len(self.capture.touches[i])
            if p is not None:
                state = f"done    {p[0]:6.0f} forward  {p[1]:+6.0f} left  (height {p[2]:+.0f})"
            elif n >= 2:
                state = "touches don't agree: touch it again"
            else:
                state = f"{n} of 2 touches"
            rows.append(f"{i}  {PLACES[i]:<12} {state}")
        return "\n".join(rows)

    def tick(self):
        import time
        self.rows.config(text=self.table())
        if self.bus is None and not self.connect():
            self.root.after(1500, self.tick)
            return
        try:
            angles = [to_rad(self.bus.position(j["id"]), j["direction"]) for j in
                      (self.cal["joints"][n] for n in NAMES)]
        except (BusError, OSError):
            self.drop()
            self.root.after(500, self.tick)
            return
        point, lean = self.capture.tip(angles)
        self.live.config(text=f"tip: {point[0]:.0f} forward, {point[1]:+.0f} left, {point[2]:.0f} up (mm)   "
                              f"lean {lean:.0f} deg")
        message, event = self.capture.update(time.monotonic(), angles)
        self.say(message, "forestgreen" if event == "saved" or message.startswith("Got it") else "black")
        self.rows.config(text=self.table())
        if self.capture.done():
            self.capture.save()
            self.finished = True
            self.say("All saved. Set the arm down, then close this window.", "forestgreen")
            self.root.update()
            self.drop()
            beep("done")
            return
        if event:
            self.root.update()
            beep(event)
        self.root.after(30, self.tick)

    def run(self):
        self.root.after(100, self.tick)
        self.root.mainloop()
        self.drop()
        print(f"Saved {OUT}" if self.finished else "Closed before every marker was done. Nothing saved.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter (found automatically if left out)")
    ap.add_argument("--only", type=int, nargs="+", choices=list(EXPECTED), help="redo just these markers")
    args = ap.parse_args()
    if args.only and not OUT.exists():
        sys.exit(f"--only needs {OUT.name} from a full run first.")
    Window(args.port, args.only).run()


if __name__ == "__main__":
    main()
