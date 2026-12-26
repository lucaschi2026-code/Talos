"""The first thing every program that moves the arm shows: "Is this where the arm should rest?"

Yes keeps the saved rest position. No lets you put the arm where you want it by hand. Until one of
those is done nothing else opens, and this window never moves the arm: it only turns its motors off
(after telling you to hold it) and on again, to hold still where you put it.

    if not ask_rest(arm, "B"):      # closed without answering: quit
        return
"""

import tkinter as tk

import mujoco
import numpy as np

from bus import BusError
from joints import SIM_MODEL
from reach import Reach
from rest import REST, Rest, past_limit

SIZE = 440, 560             # px, height and width of the picture of the arm
EVERY = 100                 # ms between looks at the arm
LOST = 5                    # reads in a row without an answer


class Asking:
    """What each button does. No window here, so it can be tested."""

    def __init__(self, arm, rest, reach, key="B"):
        self.arm, self.rest, self.reach, self.key = arm, rest, reach, key
        self.angles, self.torque = arm.read()[0], arm.torque_is_on()
        self.stage, self.note, self.lost, self.answer = "confirm", "", 0, None
        if rest.pose is None:
            self.no()

    def look(self):
        try:
            self.angles, self.lost = self.arm.read()[0], 0
        except BusError:
            self.lost += 1

    def shown(self):
        """The pose to draw: the saved one while asking about it, then the arm itself."""
        return self.rest.pose if self.stage == "confirm" else self.angles

    def words(self):
        """(question, what to know, the main button, the other button or None)"""
        if self.stage == "confirm":
            there = "The arm is there now." if not self.rest.away(self.angles) else \
                f"The arm is somewhere else now. It won't move yet: press {self.key} later to send it there."
            return "Is this where the arm should rest?", there, "Yes, use this", "No, pick a new one"
        back = "Back" if self.rest.pose is not None else None
        if self.stage == "hold":
            return "Hold the arm with your hand", "The next button turns its motors off, and it goes limp.", \
                "I'm holding it", back
        if self.stage == "place":
            return "Put the arm where it should rest", "Out of the camera's view and off the table. Keep holding it, " \
                "then press the button.", "Rest here", None
        return "Saved. Let go slowly", "It goes back here after every move.", "Start", None

    def yes(self):
        """The main button."""
        self.note = ""
        try:
            if self.stage == "confirm" or self.stage == "saved":
                self.answer = True
            elif self.stage == "hold":
                self.arm.release()
                self.torque, self.stage = False, "place"
            else:
                self._save()
        except BusError as e:
            self.note = f"The arm didn't answer: {e}. Try again."

    def no(self):
        """The other button."""
        self.note = ""
        if self.stage == "confirm":
            self.stage = "hold" if self.torque else "place"
        elif self.stage == "hold" and self.rest.pose is not None:
            self.stage = "confirm"

    def _save(self):
        q = self.arm.read()[0]
        bad = past_limit(q, self.arm.low, self.arm.high)
        hits = self.rest.touches(self.reach, np.clip(q, self.arm.low, self.arm.high))
        if bad or hits:                     # still limp, so they can just move it
            self.note = bad or f"Not saved: there it touches the {hits}. Move it a little and try again."
            return
        self.arm.hold()
        self.torque, self.angles = True, self.arm.read()[0]
        self.rest.save(np.clip(self.angles, self.arm.low, self.arm.high))
        self.stage = "saved"


class Picture:
    """The arm in a pose, as a tkinter image. None if this computer can't draw it."""

    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(str(SIM_MODEL))
        self.d, self.cam = mujoco.MjData(self.m), mujoco.MjvCamera()
        self.cam.lookat[:] = 0.06, 0, 0.17
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 0.95, 135, -18
        try:
            self.renderer = mujoco.Renderer(self.m, *SIZE)
        except Exception:                   # no graphics: the words still do
            self.renderer = None

    def __call__(self, q):
        if self.renderer is None:
            return None
        self.d.qpos[:6] = q
        mujoco.mj_forward(self.m, self.d)
        self.renderer.update_scene(self.d, self.cam)
        return tk.PhotoImage(data=b"P6 %d %d 255\n" % (SIZE[1], SIZE[0]) + self.renderer.render().tobytes(), format="PPM")

    def close(self):
        if self.renderer is not None:
            self.renderer.close()


class Window:
    def __init__(self, asking):
        self.asking, self.drawn = asking, None
        self.root = tk.Tk()
        self.root.title("Talos: rest position")
        self.root.resizable(False, False)
        self.title = tk.Label(self.root, font=("Segoe UI", 20, "bold"))
        self.about = tk.Label(self.root, font=("Segoe UI", 12), wraplength=SIZE[1] - 20, justify="center", height=2)
        self.image = tk.Label(self.root)
        self.note = tk.Label(self.root, font=("Segoe UI", 12), wraplength=SIZE[1] - 20, fg="#b00020", height=2)
        row = tk.Frame(self.root)
        self.main = tk.Button(row, font=("Segoe UI", 14, "bold"), width=16, command=self.yes)
        self.other = tk.Button(row, font=("Segoe UI", 14), width=16, command=self.no)
        for w in self.title, self.about, self.image, self.note, row:
            w.pack(padx=20, pady=6)
        self.main.pack(side="left", padx=6, pady=(0, 8))
        self.root.bind("<Return>", lambda e: self.yes())
        self.root.bind("<Escape>", lambda e: self.root.destroy())
        self.picture = Picture()
        self.root.attributes("-topmost", True)
        self.root.after(500, lambda: self.root.attributes("-topmost", False))
        self.root.focus_force()
        self.show()
        self.root.after(EVERY, self.tick)

    def yes(self):
        self.asking.yes()
        self.show()

    def no(self):
        self.asking.no()
        self.show()

    def show(self):
        a = self.asking
        if a.answer is not None:
            self.root.destroy()
            return
        title, about, main, other = a.words()
        self.title["text"], self.about["text"], self.main["text"] = title, about, main
        self.note["text"] = "The arm isn't answering: check the 12 V plug and the USB cable" if a.lost >= LOST else a.note
        if other:
            self.other["text"] = other
            self.other.pack(side="left", padx=6, pady=(0, 8))
        else:
            self.other.pack_forget()
        q = np.asarray(a.shown())
        if self.drawn is None or np.abs(q - self.drawn).max() > np.radians(0.5):
            self.drawn, self.shot = q.copy(), self.picture(q)
            if self.shot is not None:
                self.image["image"] = self.shot

    def tick(self):
        self.asking.look()
        self.show()
        if self.asking.answer is None:
            self.root.after(EVERY, self.tick)

    def run(self):
        self.root.mainloop()
        self.picture.close()


def ask_rest(arm, key="B", path=REST):
    """Ask before anything else happens. key: what sends the arm there in this program. False: they closed the window."""
    asking = Asking(arm, Rest(path), Reach(arm.low, arm.high, thing="cube"), key)
    Window(asking).run()
    if not asking.answer:
        print("Closed without choosing a rest position. The arm is " + (
            "still holding." if asking.torque else "limp."), flush=True)
    return bool(asking.answer)
