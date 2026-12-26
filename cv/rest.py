"""Where the arm rests between moves: you put it there by hand once, and it's kept in rest.json.

Every program that moves the arm asks about it as it starts (ask_rest.py). The R key in aim_test.py and
pick.py changes it later: pressed with the motors on it asks you to hold the arm, then goes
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
LIMP_SPARE = np.radians(25)     # a limp arm folds past its limits (the elbow by 7 deg), and RealArm.hold() eases it
                                # back. Further than this it can't go, so the reading itself must be wrong
PAST = (("base", "turned too far right", "turned too far left"),      # joint, past its low limit, past its high one
        ("shoulder", "leaning too far back", "leaning too far forward"),
        ("elbow", "too straight", "bent too far"), ("wrist", "bent too far up", "bent too far down"),
        ("wrist roll", "turned too far", "turned too far"))
PLACE = "Put the arm where it should rest, out of the camera's view. Hold it there and press R."


def past_limit(angles, low, high):
    """What to tell the user if a joint reads further past its limit than it can go, or None."""
    for (name, under, over), q, a, b in zip(PAST, angles, low, high):
        by = max(a - q, q - b)
        if by > LIMP_SPARE:
            return f"The {name} is {under if q < a else over}, by {np.degrees(by):.0f} deg. It can't really go that far, so its zero is off."
    return None


class Rest:
    def __init__(self, path=None):
        self.path, self.asked = path, -SURE
        self.pose, self.choosing = None, False      # choosing: limp, being moved to where it should rest
        if path and Path(path).exists():
            self.pose = np.radians(json.loads(Path(path).read_text())["joints_deg"])

    def away(self, angles):
        """Is there a rest position, and is the arm somewhere else?"""
        return self.pose is not None and np.abs(np.asarray(angles) - self.pose)[:5].max() > THERE

    @staticmethod
    def touches(reach, q):
        """What the arm touches there, or None. The cube can move, so it doesn't count."""
        reach.place_thing((5000, 5000), 0)
        depth, what = reach.touching(q)
        return " and the ".join(sorted(what)) if depth > TOUCHING else None

    def save(self, q):
        self.pose = np.array(q, float)
        if self.path:
            Path(self.path).write_text(json.dumps(dict(
                about="Where the arm goes back to after each move. The programs ask about it as they start",
                joints_deg=[round(float(v), 2) for v in np.degrees(self.pose)],
                time=datetime.now().isoformat(timespec="seconds")), indent=2) + "\n")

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
        hits = self.touches(reach, driver.goal)
        if hits:
            return f"Not saved: there it touches the {hits}. Press R twice to move it."
        self.save(driver.goal)
        return "Rest position saved. Let go slowly. It comes back here after every move."
