"""Where the arm rests between moves: you put it there by hand once, and it's kept in rest.json.

The R key, in aim_test.py and pick.py. Pressed with the motors on it asks you to hold the arm, then goes
limp; pressed again, wherever you hold the arm is its rest position from then on.
"""

import json
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from reach import TOUCHING

REST = Path(__file__).resolve().with_name("rest.json")
THERE = np.radians(3)       # no joint further off than this: it's already resting
SURE = 10                   # s: the second press counts only this soon after the warning
HOLD = "Hold the arm, then press R again: it goes limp so you can move it."
PLACE = "Put the arm where it should rest, out of the camera's view. Hold it there and press R."


class Rest:
    def __init__(self, path=None):
        self.path, self.asked = path, -SURE
        self.pose, self.choosing = None, False      # choosing: limp, being moved to where it should rest
        if path and Path(path).exists():
            self.pose = np.radians(json.loads(Path(path).read_text())["joints_deg"])

    def away(self, angles):
        """Is there a rest position, and is the arm somewhere else?"""
        return self.pose is not None and np.abs(np.asarray(angles) - self.pose)[:5].max() > THERE

    def press(self, driver, reach, wrong):
        """The R key. Returns what to tell the user. `wrong` is the check before the motors come on."""
        if driver.torque:
            if time.monotonic() - self.asked > SURE:
                self.asked = time.monotonic()
                return HOLD
            self.asked = -SURE
            driver.set_torque(False)
            self.choosing = not driver.torque
            return driver.note or PLACE
        bad = wrong(driver.angles)
        if bad:
            return bad
        driver.set_torque(True)
        if not driver.torque:
            return driver.note
        self.choosing = False
        reach.place_thing((5000, 5000), 0)      # the cube can move: only the table, the phone and the arm itself count
        depth, what = reach.touching(driver.goal)
        if depth > TOUCHING:
            return f"Not saved: there it touches the {' and the '.join(sorted(what))}. Press R twice to move it."
        self.pose = driver.goal.copy()
        if self.path:
            Path(self.path).write_text(json.dumps(dict(
                about="Where the arm goes back to after each move. Set with the R key in aim_test.py or pick.py",
                joints_deg=[round(float(v), 2) for v in np.degrees(self.pose)],
                time=datetime.now().isoformat(timespec="seconds")), indent=2) + "\n")
        return "Rest position saved. Let go slowly. It comes back here after every move."
