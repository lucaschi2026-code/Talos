"""How well does the arm aim? It hovers over the creeper, and you nudge it until it's exactly above.

    control\\run.bat ..\\cv\\aim_test.py --port COM3

Close the other camera and drive windows first. This one shows the camera, and nothing moves until
you press a key:

    T        motors on / off. Off makes the arm go limp: HOLD IT FIRST
    G        go: hover with the closed fingertips 60 mm above the table, over the red dot
    arrows   nudge it 1 mm, in the directions of the picture
    H / L    higher / lower, 2 mm
    Enter    it's exactly above the neck: save how far it had to be nudged (cv/aim.json)
    B        back the way it came, so the camera can see the creeper again
    Space    STOP: hold exactly where it is
    Esc      quit. The arm keeps holding; press T before quitting to let it go limp

It moves slowly, folds up high before it turns, and never goes lower than just above the creeper. If
a joint falls behind where it should be, something's in the way and it stops. It doesn't know about
the clamps, or anything else on the table.
"""

import argparse
import json
import sys
import textwrap
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "control"))
from bus import BusError  # noqa: E402
from find_markers import MarkerFinder  # noqa: E402
from find_object import camera_position, find  # noqa: E402
from phone_camera import PORT, PhoneCamera  # noqa: E402
from reach import CREEPER_BOX, JAW, CantReach, Reach  # noqa: E402
from see_markers import GREEN, RED, WHITE, YELLOW, draw, screen_room, summary, waiting, where, write  # noqa: E402

OUT = HERE / "aim.json"
WINDOW = "Talos: aim test"
SPEED = np.radians(20)          # rad/s for the fastest joint. The drive keys go 45 deg/s
LAG = np.radians(8)             # a joint this far behind where it should be ...
LAG_FOR = 0.3                   # s ... for this long means something's in the way
LOST = 5                        # reads in a row without an answer before the move is dropped
STILL = np.radians(0.3)         # no joint moving more than this over half a second: it has settled
HEIGHT = 60                     # mm: fingertips above the table
LOWEST = CREEPER_BOX[2] + 3     # mm
NUDGE, NUDGE_UP, FURTHEST = 1.0, 2.0, 30.0      # mm: one arrow press, one H / L, the most it can add up to
SEEN, SEEN_FOR, AGREE = 8, 0.8, 2.0     # the creeper must be found this often, over this many s, within this many mm
LIMP_SPARE = np.radians(0.5)    # a joint may be this far past its limit when the motors come on


class Driver(threading.Thread):
    """Owns the arm: reads it and moves it along a route, 50 times a second."""

    def __init__(self, arm, tick=0.02):
        super().__init__(daemon=True)
        self.arm, self.tick = arm, tick
        self.lock = threading.RLock()
        self.angles, self.loads = arm.read()
        self.torque = arm.torque_is_on()
        if self.torque:
            arm.hold()              # already holding: make sure the goals are where it is
        self.goal = self.angles.copy()
        self.route, self.behind, self.lost = [], 0.0, 0
        self.note = ""              # why it stopped by itself, for the screen
        self.past = deque()
        self.running = True

    def run(self):
        last = time.monotonic()
        while self.running:
            time.sleep(self.tick)
            now = time.monotonic()
            self.step(now, min(now - last, 0.05))
            last = now

    def step(self, now, dt):
        with self.lock:
            try:
                self.angles, self.loads = self.arm.read()
                self.lost = 0
                self.past.append((now, self.angles))
                while self.past[0][0] < now - 0.5:
                    self.past.popleft()
                if not self.torque or not self.route:
                    self.behind = 0.0
                    return
                left = self.route[0] - self.goal
                far = np.abs(left).max()
                self.goal = self.goal + left * min(1.0, SPEED * dt / far) if far > 0 else self.route[0].copy()
                if far <= SPEED * dt:
                    self.route.pop(0)
                self.arm.write(self.goal)
                late = np.abs(self.goal - self.angles)[:JAW].max() > LAG
                self.behind = self.behind + dt if late else 0.0
                if self.behind > LAG_FOR:
                    self._halt("Stopped: something is in the arm's way.")
            except BusError:
                self.lost += 1
                if self.lost == LOST and self.route:
                    self.route, self.note = [], "The arm stopped answering, so the move was dropped."

    def _halt(self, note):
        self.route, self.note, self.behind = [], note, 0.0
        self.goal = self.angles.copy()
        if self.torque:
            self.arm.write(self.goal)

    def stop(self):
        with self.lock:
            try:
                self._halt("Stopped: holding here.")
            except BusError:
                self.note = "STOP didn't get through: pull the 12 V plug if it's still moving."

    def go(self, stops):
        with self.lock:
            self.route, self.note = [np.array(s, float) for s in stops], ""

    def set_torque(self, on):
        with self.lock:
            self.route = []
            try:
                (self.arm.hold if on else self.arm.release)()
                self.torque, self.note = on, ""
                self.angles, self.loads = self.arm.read()
            except BusError as e:
                self.note = f"Couldn't change the motors: {e}"
            self.goal = self.angles.copy()

    def settled(self):
        with self.lock:
            q = np.array([a for _, a in self.past])
            return not self.lost and not self.route and len(q) > 3 and self.past[-1][0] - self.past[0][0] > 0.4 \
                and np.ptp(q, axis=0).max() < STILL


class Test:
    """What each key does. No window or camera here, so it can be tested."""

    def __init__(self, driver, reach, out=OUT):
        self.driver, self.reach, self.out = driver, reach, out
        self.recent = deque()
        self.creeper = self.camera = None       # as last seen steadily; kept while the arm hides it
        self.state = "looking"                  # looking, going, hovering, returning
        self.offset, self.height, self.back = np.zeros(2), HEIGHT, []
        self.note, self.saved = "", 0

    def see(self, t, creeper, camera, good):
        """A new picture. Only counts while the arm is out of the way."""
        if self.state != "looking":
            return
        if creeper is None or not good:
            self.recent.clear()
            self.creeper = None
            return
        self.recent.append((t, creeper))
        while self.recent[0][0] < t - 2:
            self.recent.popleft()
        spots = np.array([c.grip for _, c in self.recent])
        middle = np.median(spots, axis=0)
        steady = len(spots) >= SEEN and t - self.recent[0][0] >= SEEN_FOR \
            and np.hypot(*(spots - middle).T).max() < AGREE
        if steady:
            self.creeper = min((c for _, c in self.recent), key=lambda c: np.hypot(*(c.grip - middle)))
            self.camera = camera
        else:
            self.creeper = None

    def motors(self):
        d = self.driver
        if d.torque and self.state in ("going", "hovering", "returning"):
            self.note = "It would drop onto the creeper. Press B to go back first."
            return
        if d.torque:
            d.set_torque(False)
            self.state, self.back, self.note = "looking", [], "Motors off: the arm is limp."
            self.recent.clear()
            return
        past = [n for n, q, a, b in zip(("base", "shoulder", "elbow", "wrist", "wrist roll"), d.angles,
                                        self.reach.low, self.reach.high) if not a - LIMP_SPARE <= q <= b + LIMP_SPARE]
        if past:
            self.note = f"Lift the arm a bit by hand first: the {past[0]} is folded past its limit."
            return
        d.set_torque(True)
        self.note = "Motors on. Let go slowly."

    def go(self):
        if not self.driver.torque:
            self.note = "Turn the motors on first (T)."
        elif self.state != "looking":
            self.note = "Press B to go back first."
        elif self.creeper is None:
            self.note = "Can't see the creeper steadily yet. Keep the arm and your hands out of the way."
        else:
            self.reach.place_creeper(self.creeper.centre, self.creeper.along)
            self.reach.place_phone(self.camera)
            self.offset, self.height = np.zeros(2), HEIGHT
            try:
                goal = self.reach.over(self.creeper.grip, self.height, self.creeper.along)
                stops = self.reach.route(self.driver.goal, goal)
            except CantReach as e:
                self.note = str(e)
                return
            self.back = stops[-2::-1]
            self.driver.go(stops[1:])
            self.state, self.note = "going", ""

    def nudge(self, move=(0, 0), up=0.0):
        if self.state != "hovering":
            return
        offset, height = self.offset + move, max(LOWEST, self.height + up)
        if np.hypot(*offset) > FURTHEST:
            self.note = f"That's {FURTHEST:.0f} mm already: check that no marker, the arm or the tripod has moved."
            return
        try:
            goal = self.reach.over(self.creeper.grip + offset, height, self.creeper.along)
        except CantReach as e:
            self.note = str(e)
            return
        why = self.reach.blocked([self.driver.goal, goal])
        if why:
            self.note = f"Not moved: it would touch the {why}."
            return
        self.offset, self.height, self.note = offset, height, ""
        self.driver.go([goal])

    def save(self):
        if self.state != "hovering":
            return
        if not self.driver.settled():
            self.note = "Wait until it stops moving, then press Enter."
            return
        tip = self.reach.tip(self.driver.angles)[0]
        tries = json.loads(self.out.read_text())["tries"] if self.out.exists() else []
        tries.append(dict(time=datetime.now().isoformat(timespec="seconds"),
                          camera_mm=[round(float(v), 1) for v in self.creeper.grip],
                          nudged_mm=[round(float(v), 1) for v in self.offset],
                          height_mm=float(self.height),
                          joints_say_mm=[round(float(v), 1) for v in tip],
                          joints_deg=[round(float(v), 2) for v in np.degrees(self.driver.angles)],
                          goal_deg=[round(float(v), 2) for v in np.degrees(self.driver.goal)]))
        self.out.write_text(json.dumps(dict(
            about="aim_test.py: the arm was sent over camera_mm, and had to be moved by nudged_mm to be exactly "
                  "above it. x forward, y left. joints_say_mm: where the joints' own readings put the fingertips",
            tries=tries), indent=2) + "\n")
        self.saved += 1
        self.note = f"Saved: it was {np.hypot(*self.offset):.0f} mm off. Press B, move the creeper, and do another."

    def go_back(self):
        if self.state in ("hovering", "going", "stopped") and self.back and self.driver.torque:
            # After a stop part of the way, the way back starts with whatever is clear from here
            stops = [self.driver.goal, *self.back]
            why = self.reach.blocked(stops)
            if why:
                try:
                    stops = self.reach.route(self.driver.goal, self.back[-1])
                except CantReach as e:
                    self.note = str(e)
                    return
            self.driver.go(stops[1:])
            self.state, self.note = "returning", ""

    def stop(self):
        self.driver.stop()
        if self.state != "looking":
            self.state = "stopped"

    def tick(self):
        """Follow what the driver has done since."""
        d = self.driver
        if d.note:
            self.note, d.note = d.note, ""
            if self.state in ("going", "returning", "hovering"):
                self.state = "stopped"
        if self.state == "going" and d.settled():
            self.state = "hovering"
        elif self.state == "returning" and d.settled():
            self.state, self.back = "looking", []
            self.recent.clear()

    def headline(self):
        """(what to do now, colour)"""
        if self.driver.lost >= LOST:
            return "The arm isn't answering: check the 12 V plug and the USB cable", RED
        if self.state == "going":
            return "Moving. Space = STOP", YELLOW
        if self.state == "returning":
            return "Going back. Space = STOP", YELLOW
        if self.state == "stopped":
            return "Stopped. B = go back, or T = motors off (hold the arm)", YELLOW
        if self.state == "hovering":
            return "Arrows: put the fingertips exactly above the neck. Then Enter", GREEN
        if not self.driver.torque:
            return "Motors off. Hold the arm up out of the way, then press T", WHITE
        if self.creeper is None:
            return "Looking for the creeper...", YELLOW
        return "Ready. Hands clear, then G = go", GREEN


def lines(img, rows):
    """Write (text, colour) rows down the left side, wrapped to the picture's width."""
    y = 72
    for text, colour in rows:
        for line in textwrap.wrap(text, max(20, img.shape[1] // 12)):
            write(img, line, (15, y), colour, 0.6)
            y += 30


def picture_way(table, at, right, down):
    """The mm to move for one step right / down in the picture."""
    here, step = table.pixel([at])[0], 5.0
    way = table.mm([here + np.array([right, down]) * step])[0] - at
    return way / np.linalg.norm(way)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter (found automatically if left out)")
    args = ap.parse_args()
    from real_arm import RealArm
    finder = MarkerFinder()
    with PhoneCamera(port=PORT) as cam:
        try:
            arm = RealArm(args.port)
            arm.configure()
            driver = Driver(arm)
        except BusError as e:
            sys.exit(f"ERROR: {e}")
        test = Test(driver, Reach(arm.low, arm.high))
        driver.start()
        print(f"On the phone, open {cam.url}", flush=True)
        try:
            loop(cam, finder, driver, test)
        finally:
            driver.running = False
            driver.join(1)
            try:
                if driver.torque:
                    driver.stop()
                    print("Quit. The arm is still holding. To let it go limp: hold it, run this again and press T.")
                arm.close()
            except BusError:
                pass
    cv2.destroyAllWindows()


def loop(cam, finder, driver, test):
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    cv2.imshow(WINDOW, waiting(cam))
    room, number, picture, found, table, told = screen_room(), 0, None, {}, None, None
    keys = {2424832: (-1, 0), 2555904: (1, 0), 2490368: (0, -1), 2621440: (0, 1)}      # left, right, up, down
    while True:
        new, number = cam.read(number)
        if new is not None:
            picture, found = new, finder.detect(new)
            seen = finder.fit(found)
            table = seen or table
            cam.status, good = summary(finder, found, seen)
            # One marker hidden is fine; a marker out of place isn't
            good = seen is not None and (good or len(found) == 3)
            test.see(time.monotonic(), find(new, seen) if seen else None,
                     camera_position(seen, new.shape) if seen else None, good)
        test.tick()
        if picture is not None:
            shown = draw(picture, finder, found, table, None, room, test.creeper)
            rows = [test.headline(), (test.note, WHITE)]
            if test.state == "hovering":
                rows.append((f"nudged {where(*test.offset)}, {test.height:.0f} mm up", WHITE))
            if cam.age() > 2:
                rows.append(("No picture from the phone: keep the page open", RED))
            lines(shown, rows)
            cv2.imshow(WINDOW, shown)
        if (test.state, test.note) != told:
            told = test.state, test.note
            print(f"{test.state}: {test.note or test.headline()[0]}", flush=True)
        code = cv2.waitKeyEx(15)
        if code == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            return
        if code in keys and table is not None and test.creeper is not None:
            test.nudge(move=NUDGE * picture_way(table, test.creeper.grip, *keys[code]))
        elif code == 32:
            test.stop()
        elif code == 13:
            test.save()
        elif 0 < code < 256:
            act = {"t": test.motors, "g": test.go, "b": test.go_back, "h": lambda: test.nudge(up=NUDGE_UP),
                   "l": lambda: test.nudge(up=-NUDGE_UP)}.get(chr(code).lower())
            if act:
                act()


if __name__ == "__main__":
    main()
