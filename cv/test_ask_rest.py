"""Check the question about the rest position that every arm program starts with. No hardware, and rest.json isn't touched.

    control\\run.bat ..\\cv\\test_ask_rest.py
"""

import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "control"))
from ask_rest import LOST, Asking, Window  # noqa: E402
from bus import BusError  # noqa: E402
from joints import NAMES, load_calibration, to_rad  # noqa: E402
from reach import Reach  # noqa: E402
from rest import Rest  # noqa: E402

fails = 0


def check(ok, what):
    global fails
    print(("  ok   " if ok else "  FAIL ") + what)
    fails += not ok


class Arm:
    low, high = np.array([sorted((to_rad(j["min"], j["direction"]), to_rad(j["max"], j["direction"])))
                          for j in (load_calibration()["joints"][n] for n in NAMES)]).T

    def __init__(self, q, on):
        self.q, self.on, self.did, self.gone = np.radians(q), on, [], False

    def read(self):
        if self.gone:
            raise BusError("no answer")
        return self.q.copy(), np.zeros(6)

    def torque_is_on(self):
        return self.on

    def hold(self):
        self.read()
        self.on, self.q = True, np.clip(self.q, self.low, self.high)
        self.did.append("hold")

    def release(self):
        self.read()
        self.on = False
        self.did.append("release")


SAVED, ELSEWHERE = [-79, -28, 98, 74, 0, 0], [70, -50, 92, 80, 5, 20]
reach = Reach(Arm.low, Arm.high, thing="cube")
with tempfile.TemporaryDirectory() as tmp:
    f = Path(tmp) / "rest.json"
    a = Asking(Arm(ELSEWHERE, True), Rest(f), reach)
    check(a.stage == "hold" and a.words()[3] is None, "nothing saved yet: it goes straight to choosing")
    a.yes()
    check(a.arm.did == ["release"] and a.stage == "place", "I'm holding it: limp")
    a.arm.q = np.radians([0, 60, 60, 60, 0, 0])
    a.yes()
    check(a.stage == "place" and not a.arm.on and not f.exists() and "touches the table" in a.note, f'a bad place: "{a.note}"')
    a.arm.q = np.radians([-79, -28, 105, 74, 0, 0])
    a.yes()
    check(a.stage == "saved" and a.arm.on and a.answer is None and np.allclose(Rest(f).pose[2], Arm.high[2], atol=0.001),
          "Rest here, elbow folded past its limit: it holds, and saves the limit")
    a.yes()
    check(a.answer is True, "Start")

    Rest(f).save(np.radians(SAVED))
    before = f.read_text()
    a = Asking(Arm(SAVED, True), Rest(f), reach)
    check(a.stage == "confirm" and "there now" in a.words()[1], "next time it asks about the saved one")
    a.yes()
    check(a.answer is True and not a.arm.did and f.read_text() == before, "Yes: nothing sent to the arm, nothing changed")
    a = Asking(Arm(ELSEWHERE, True), Rest(f), reach, "R")
    check("press R later" in a.words()[1] and np.allclose(a.shown(), np.radians(SAVED)), "arm somewhere else: it says so, and shows the saved one")
    a.no()
    check(a.stage == "hold" and a.arm.on, "No: hold it first, the motors are still on")
    a.no()
    check(a.stage == "confirm" and not a.arm.did, "Back")
    a.no()
    a.arm.gone = True
    a.yes()
    check(a.stage == "hold" and "didn't answer" in a.note, f'unplugged: "{a.note}"')
    for _ in range(LOST):
        a.look()
    check(a.lost == LOST and a.answer is None, "and it stays on the question")
    a = Asking(Arm(ELSEWHERE, False), Rest(f), reach)
    a.no()
    check(a.stage == "place" and not a.arm.did, "motors already off: straight to placing it")

    # The window itself, clicked by the program
    for press, want in ((lambda w: w.main.invoke(), True), (lambda w: w.root.destroy(), None)):
        a = Asking(Arm(SAVED, True), Rest(f), reach)
        w = Window(a)
        drawn = w.shot
        w.root.after(300, lambda: press(w))
        w.run()
        check(a.answer is want and drawn is not None and not a.arm.did, f"the window {'says yes' if want else 'closed: no answer, so the program quits'}")
print("All good." if not fails else f"{fails} failed")
sys.exit(bool(fails))
