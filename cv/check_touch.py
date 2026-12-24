"""Has the calibration shifted? Touch the table in three spots by hand and compare with 2026-12-22.

    control\\run.bat ..\\cv\\check_touch.py

The motors stay OFF: you hold the arm and move it by hand. A touch counts only when you press Space
(or click the window) with the tip on the table; Backspace drops the last one. Only reads the servos;
never moves one, and never changes calibration.json or markers.json. Writes cv/touch_check.json.
"""

import argparse
import json
import sys
import time
import tkinter as tk
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "control"))
sys.path.insert(0, str(HERE))
from bus import TORQUE, BusError  # noqa: E402
from joints import NAMES, OFFSET, ArmBus, decode_offset, load_calibration, to_rad  # noqa: E402
from touch_markers import JAW_MAX, OUT as MARKERS, STILL, Fingertip, beep  # noqa: E402

SAVE = HERE / "touch_check.json"
NEAR = 70               # mm: wide, since a shifted joint puts the reading off
ANYWHERE = 110          # mm: the third spot can be any bare table this close to GRAB
HEIGHT = 60             # mm: a touch may read this far off the table
STILL_FOR = 0.4         # s
TOUCHES = 3             # at each spot
LIFT = 25               # mm: the tip must rise this far between touches
SPREAD = 8.0            # mm: touches of one spot differing by more than this mean something gives
SHIFTED = 10.0          # mm: more than this from 2026-12-22 isn't just touching by hand (that was within 5)
GRAB = (205.0, -125.0)  # about where the cube was
STRAIGHT = 12           # deg off straight down allowed at the grab spot


def spots(markers):
    """[(name, what to do, x, y, table height there, lean range in deg)]"""
    m = {int(k): v["centre_mm"] for k, v in markers.items()}
    a = np.array([[x, y, 1] for x, y, _ in m.values()])
    plane = np.linalg.lstsq(a, np.array([z for *_, z in m.values()]), rcond=None)[0]
    return [("marker 1", "Marker 1 (front right): lean the gripper, middle of the edge on the middle", *m[1], (8, 90)),
            ("marker 3", "Marker 3 (right side): lean the gripper, middle of the edge on the middle", *m[3], (8, 90)),
            ("bare table", "Any bare table between marker 1 and the arm: point the gripper straight down", *GRAB,
             plane, (0, STRAIGHT))]


class Check:
    """Keeps the touches, one spot after another. No hardware here."""

    def __init__(self, tip, where):
        self.tip, self.where = tip, where
        self.touches = [[] for _ in where]       # each: (point in mm, joint angles)
        self.recent, self.lift = deque(), None   # lift: the height to rise past before the next touch

    def now(self):
        return next((i for i, t in enumerate(self.touches) if len(t) < TOUCHES), None)

    def heights(self, i):
        """How far each touch reads above (+) or below (-) the table there, in mm."""
        z = self.where[i][4]
        return [float(p[2] - (z if np.ndim(z) == 0 else z @ [p[0], p[1], 1])) for p, _ in self.touches[i]]

    def update(self, t, angles):
        self.recent.append((t, np.asarray(angles)))
        while len(self.recent) > 2 and self.recent[1][0] <= t - STILL_FOR:
            self.recent.popleft()
        if self.lift is not None and self.tip(angles)[0][2] > self.lift:
            self.lift = None

    def touch(self):
        """Space was pressed. Returns (message, True if it counted)."""
        i = self.now()
        if self.lift is not None:
            return "Lift the arm first, then touch again.", False
        a = np.array([q for _, q in self.recent])
        if i is None or len(a) < 3 or self.recent[-1][0] - self.recent[0][0] < STILL_FOR:
            return "Not ready yet. Press Space again.", False
        if np.ptp(a, axis=0).max() > STILL:
            return "It was moving. Hold still and press Space again.", False
        q = np.median(a, axis=0)
        point, lean = self.tip(q)
        name, _, x, y, z, (least, most) = self.where[i]
        flat = np.ndim(z) == 0
        if np.hypot(point[0] - x, point[1] - y) > (NEAR if flat else ANYWHERE):
            return f"That's not at the {name}. Check the spot and press Space again.", False
        if abs(point[2] - (z if flat else z @ [point[0], point[1], 1])) > HEIGHT:
            return "That reads far off the table. Try again.", False
        if q[NAMES.index("gripper")] > JAW_MAX:
            return "Close the jaw, then press Space again.", False
        if not least <= lean <= most:
            return ("Lean the gripper more" if lean < least else "Point it straighter down") + ", then press Space.", False
        self.touches[i].append((point, q))
        self.lift = point[2] + LIFT
        return "Got it. Lift the arm.", True

    def undo(self):
        for t in reversed(self.touches):
            if t:
                t.pop()
                self.lift = None
                return

    def verdict(self):
        h = [self.heights(i) for i in range(len(self.where))]
        if max(np.ptp(x) for x in h) > SPREAD:
            return "The same spot reads differently each time, so something in the arm gives."
        if max(abs(np.median(x)) for x in h) <= SHIFTED:
            return "By hand, the heights still match. The calibration hasn't shifted."
        return "The heights are steady, but don't match any more. The calibration has shifted."


class Window:
    def __init__(self, port):
        self.port, self.bus, self.cal, self.zeros = port, None, load_calibration(), None
        self.check = Check(Fingertip(), spots(json.loads(MARKERS.read_text())["markers"]))
        self.root = tk.Tk()
        self.root.title("Talos: has the calibration shifted?")
        self.root.geometry("1000x560")
        self.root.configure(bg="white")
        self.note, self.until = "", 0.0
        self.root.bind("<space>", lambda e: self.press())
        self.root.bind("<Button-1>", lambda e: self.press())
        self.root.bind("<BackSpace>", lambda e: (self.check.undo(), self.save()))
        self.big = tk.Label(self.root, font=("Segoe UI", 28, "bold"), bg="white", wraplength=950, height=4)
        self.big.pack(pady=(20, 10))
        self.rows = tk.Label(self.root, font=("Consolas", 16), bg="white", justify="left")
        self.rows.pack()
        self.live = tk.Label(self.root, font=("Segoe UI", 13), bg="white", fg="gray", wraplength=950,
                             text="Space: record a touch.   Backspace: drop the last one.   Numbers: how far each reads off the table.")
        self.live.pack(side="bottom", pady=12)

    def say(self, text, colour="black"):
        self.big.config(text=text, fg=colour)

    def connect(self):
        ids = [self.cal["joints"][n]["id"] for n in NAMES]
        try:
            if self.bus is None:
                self.bus = ArmBus(self.port)
            self.bus.require(ids)
            if any(self.bus.read1(sid, TORQUE) for sid in ids):
                self.say("The motors are on. Hold the arm up, then unplug the 12 V and plug it back in.", "firebrick")
                self.drop()
                return False
            if self.zeros is None:
                self.zeros = {n: decode_offset(self.bus.read2(self.cal["joints"][n]["id"], OFFSET)) for n in NAMES}
                for n in NAMES:
                    want = self.cal["joints"][n]["offset"]
                    print(f"{n:<11} stored zero {self.zeros[n]:6d}, calibration {want:6d}"
                          + ("" if self.zeros[n] == want else "   <- DIFFERENT"), flush=True)
            return True
        except (BusError, OSError, SystemExit):
            self.drop()
            self.say("Waiting for the arm. Plug in the USB and the 12 V.", "firebrick")
            return False

    def drop(self):
        if self.bus is not None:
            self.bus.close()
            self.bus = None

    def table(self):
        rows = []
        for i, w in enumerate(self.check.where):
            h = self.check.heights(i)
            rows.append(f"{w[0]:<11} {len(h)} of {TOUCHES}   " + "  ".join(f"{v:+4.0f} mm" for v in h))
        return "\n".join(rows)

    def press(self):
        if self.bus is None or self.check.now() is None:
            return
        self.note, ok = self.check.touch()
        self.until = time.monotonic() + 2.0
        if ok:
            p, q = next(t[-1] for t in reversed(self.check.touches) if t)
            print("touch", p.round(1).tolist(), "joints", np.degrees(q).round(1).tolist(), flush=True)
            self.save()
        beep("saved" if ok else "refused")

    def save(self):
        """After every touch, so closing the window early loses nothing."""
        SAVE.write_text(json.dumps(dict(
            when=datetime.now().isoformat(timespec="seconds"), stored_zeros=self.zeros,
            verdict=self.check.verdict() if self.check.now() is None else None,
            spots=[dict(name=w[0], off_the_table_mm=[round(v, 1) for v in self.check.heights(i)],
                        touches=[dict(point_mm=p.round(1).tolist(), joints_deg=np.degrees(q).round(2).tolist())
                                 for p, q in self.check.touches[i]])
                   for i, w in enumerate(self.check.where)]), indent=2) + "\n")

    def tick(self):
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
        self.check.update(time.monotonic(), angles)
        self.rows.config(text=self.table())
        i = self.check.now()
        if i is None:
            self.finish()
            return
        if time.monotonic() < self.until:
            self.say(self.note, "forestgreen" if self.note.startswith("Got it") else "firebrick")
        else:
            self.say(self.check.where[i][1] + ". Tip on the table, then press Space.")
        self.root.after(30, self.tick)

    def finish(self):
        self.save()
        self.say(self.check.verdict() + " Set the arm down.", "forestgreen")
        print(self.table(), self.check.verdict(), sep="\n", flush=True)
        self.root.update()
        self.drop()
        beep("done")

    def run(self):
        self.root.after(100, self.tick)
        self.root.after(300, self.root.focus_force)
        self.root.mainloop()
        self.drop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter (found automatically if left out)")
    Window(ap.parse_args().port).run()


if __name__ == "__main__":
    main()
