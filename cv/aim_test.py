"""How well does the arm aim? It hovers over the cube, and you nudge it until it's exactly above.

    control\\run.bat ..\\cv\\aim_test.py --port COM3

Close the other camera and drive windows first. This one shows the camera, and nothing moves until
you press a key:

    T        motors on / off. Off makes the arm go limp: HOLD IT FIRST
    G        go: hover with the closed fingertips 25 mm above the cube, over the red cross
    arrows   nudge it 1 mm, in the directions of the picture
    H / L    higher / lower, 2 mm
    Enter    it's exactly above the cube's middle: save how far it had to be nudged (cv/aim.json)
    B        back to where it rests, so the camera can see the cube again
    R        choose where it rests: hold the arm, R twice, put it there by hand, R once more
    Space    STOP: hold exactly where it is
    Esc      quit. The arm keeps holding; press T before quitting to let it go limp

It moves slowly, folds up high before it turns, and never goes lower than just above the cube. If
a joint falls behind where it should be, something's in the way and it stops. It doesn't know about
the clamps, or anything else on the table.

The arm sags a few mm under its own weight. The joints feel that, so once it's there it lifts itself
to where it should be. What's left for you to nudge is the miss the joints can't feel.
"""

import argparse
import json
import sys
import textwrap
import threading
import time
import traceback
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
from find_blocks import HEIGHT as CUBE, find_blocks  # noqa: E402
from find_object import camera_position, lifted  # noqa: E402
from phone_camera import PORT, PhoneCamera  # noqa: E402
from reach import CUBE_BOX, JAW, ROLL, CantReach, Reach  # noqa: E402
from ask_rest import ask_rest  # noqa: E402
from rest import REST, Rest, past_limit  # noqa: E402
import table as tables  # noqa: E402
from touch_markers import Fingertip  # noqa: E402
from see_markers import GREEN, RED, WHITE, YELLOW, draw, screen_room, summary, waiting, where, write  # noqa: E402

OUT = HERE / "aim.json"
WINDOW = "Talos: aim test"
SPEED = np.radians(20)          # rad/s for the fastest joint. The drive keys go 45 deg/s
LAG = np.radians(8)             # from half of this far behind on, everything slows down for the joint, and at this it waits
STUCK, STANDS = np.radians([7, 6])      # rad, rad/s: a joint this far behind that moves slower than this ...
LAG_FOR = 0.2                   # s ... for this long means something's in the way
GIVES_FOR = 0.6                 # s: or that far behind for this long, moving or not: it's pushing something along
TRAILS = 0.2                    # s: the joints follow about 0.1 s late, so it's where they should have been this lately that counts
RAMP = np.radians(200)          # rad/s^2: how quickly a move gets up to speed, and slows down at the end
LOST = 5                        # reads in a row without an answer before the move is dropped
STILL = np.radians(0.3)         # no joint moving more than this over half a second: it has settled
HEIGHT = 50                     # mm: fingertips above the table
LOWEST = CUBE_BOX[2] + 3     # mm
NUDGE, NUDGE_UP, FURTHEST = 1.0, 2.0, 30.0      # mm: one arrow press, one H / L, the most it can add up to
SEEN, SEEN_FOR, AGREE = 8, 0.8, 2.0     # the cube must be found this often, over this many s, within this many mm
TRIMS, TRIM_TO, TRIM_MOST = 4, 0.7, 12.0       # sag: at most this many goes, until within this, and never more (mm)
CLEAR = 3.0                     # mm: with a guard, the lowest edge of the fingers never goes down past this
BACK_UP = 16.0                  # mm: if it does get that low, it goes this much back up the way it came
TOO_LOW = "Stopped: the fingers were getting too close to the table, so it went back up a little."
TOLD_LEAST = 0.0                # mm: nor is it ever told to go lower than this, sag and all
SPOTS = 6                       # tries to do, in different places
OPENING_BY, TOLD_OPEN = np.radians([1, 15])     # rad: the jaw is opening once it moved this far; and it gets its strength anyway
                                # once it was told to be this much further open, in case something holds it
GRIP_REACH = np.radians(8)      # how far past where it met something the jaw is told to go, to keep pushing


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
        self.route, self.behind, self.lost, self.speed = [], 0.0, 0, SPEED
        self.pushing = 0.0          # s: how long a joint has been far behind
        self.ahead, self.pace = [], 0.0         # rad from each stop to the last one; rad/s right now
        self.sent = deque()                     # (when, goal), lately
        self.note = ""              # why it stopped by itself, for the screen
        self.past = deque()
        self.met = None             # rad: where the jaw met what it's holding, or None. See grip()
        self.strength = 0           # %: what the jaw may use now. 0: not known yet
        self.stronger = None        # (rad, %): once the jaw is open further than that, it may use this much strength
        self.guard = None           # guard(angles): mm between the fingers and what they mustn't get closer to
        self.watch = None           # watch(angles, goal), at every reading on the way: a pose to stop at, or None. See go()
        self.trail = deque(maxlen=400)          # the goals sent lately, to go back along
        self.running = True

    def run(self):
        last = time.perf_counter()      # monotonic() only counts in steps of 16 ms on Windows: the arm would go in jerks
        while self.running:
            time.sleep(max(0.002, self.tick - (time.perf_counter() - last)))       # less the time this step took
            now = time.perf_counter()
            try:
                self.step(now, min(now - last, 0.05))
            except Exception as e:          # a mistake in here must not leave the arm without its driver
                traceback.print_exc()
                with self.lock:
                    self.watch = None
                    try:
                        self._halt(f"Stopped: something went wrong in the program ({type(e).__name__}).")
                    except BusError:
                        pass
            last = now

    def step(self, now, dt):
        with self.lock:
            try:
                self.angles, self.loads = self.arm.read()
                self.lost = 0
                self.past.append((now, self.angles))
                while self.past[0][0] < now - 0.5:
                    self.past.popleft()
                if self.stronger and (self.angles[JAW] > self.stronger[0] or self.goal[JAW] > self.stronger[0] + TOLD_OPEN):
                    self.arm.limit_jaw(self.stronger[1])
                    self.strength, self.stronger = self.stronger[1], None
                if not self.torque or not self.route:
                    self.behind = 0.0
                    return
                stop = self.watch and self.watch(self.angles, self.goal)
                if stop is not None and not (self.guard and self.guard(self.angles) < CLEAR):     # then it backs up instead
                    self.route, self.watch, self.behind, self.goal = [], None, 0.0, stop
                    self.arm.write(self.goal)
                    return
                behind = min((np.abs(g - self.angles)[:JAW] for _, g in self.sent), key=np.max, default=np.zeros(JAW))
                goal, passed = self._next_goal(dt, np.clip(2 - 2 * behind.max() / LAG, 0, 1))
                if self.guard and self._too_low(goal):
                    self._back_up()
                    return
                self.goal = goal
                self.trail.append(goal)
                del self.route[:passed], self.ahead[:passed]
                self.arm.write(self.goal)
                self.sent.append((now, goal))
                while self.sent[0][0] < now - TRAILS:
                    self.sent.popleft()
                k, (was, at) = behind.argmax(), next(p for p in self.past if p[0] > now - TRAILS / 2)
                late = behind[k] > STUCK and abs(self.angles[k] - at[k]) < STANDS * (now - was) + 1e-3
                self.pushing = self.pushing + dt if behind[k] > STUCK else 0.0
                self.behind = self.behind + dt if late else 0.0
                if self.behind > LAG_FOR or self.pushing > GIVES_FOR:
                    self._halt("Stopped: something is in the arm's way.")
            except BusError:
                self.lost += 1
                if self.lost == LOST and self.route:
                    self.route, self.note = [], "The arm stopped answering, so the move was dropped."

    def _next_goal(self, dt, ease):
        """(where to be `dt` from now, how many stops that passes). It gets up to speed and slows down gently.
        ease: 0 to 1, how much of its speed it may use, for a joint that can't keep up."""
        def way(a, b):
            d = b - a
            if self.met is not None:
                d[JAW] = 0.0                # the grip has its own way
            return d, np.abs(d).max()

        goal, (left, far), passed = self.goal, way(self.goal, self.route[0]), 0
        self.pace = min(self.speed, self.pace + RAMP * dt, max(RAMP * dt, np.sqrt(2 * RAMP * (far + self.ahead[0]))))
        room = self.pace * dt * ease
        while far <= room or far == 0:
            goal, room, passed = goal + left, room - far, passed + 1
            if passed == len(self.route):
                return goal, passed
            left, far = way(goal, self.route[passed])
        return goal + left * room / far, passed

    def _too_low(self, goal):
        """On the way down, and either already at the limit or being sent through the table."""
        after = self.guard(goal)
        return after < self.guard(self.goal) and (after < TOLD_LEAST or self.guard(self.angles) < CLEAR)

    def _back_up(self):
        """Stop, and go back up a little the way it came. Only holding still would let it sag lower."""
        low, back, self.watch = self.guard(self.goal), [], None
        while self.trail and (not back or self.guard(back[-1]) < low + BACK_UP):
            back.append(self.trail.pop())
        jaw = self.angles[JAW]
        self._set([np.append(q[:JAW], jaw) for q in back])
        self.behind, self.met, self.speed = 0.0, None, SPEED        # a watch may have slowed it to a standstill
        self.goal = np.append(self.goal[:JAW], jaw)
        self.arm.write(self.goal)
        self.note = TOO_LOW

    def grip(self, met, strength):
        """Hold what the jaw met at this angle: keep pushing past it, with the motor capped at `strength` %, so it
        follows if the thing settles. What go() says about the jaw is ignored meanwhile. met=None: let go. The jaw's motor
        pushes on for 0.1 to 0.2 s after it's told to open, so it only gets more strength once it's opening: it would squeeze
        harder first, and a block that's held by its edge shoots out (2026-12-27)."""
        with self.lock:
            try:
                if met is None:
                    if self.met is not None:        # it opens from where it is, not from where it was pushing to
                        self.goal = np.append(self.goal[:JAW], self.angles[JAW])
                        self.arm.write(self.goal)
                self.stronger = None
                if met is None and 0 < self.strength < strength:
                    self.stronger = self.angles[JAW] + OPENING_BY, strength
                else:                       # less strength counts at once: it's about to close
                    self.arm.limit_jaw(strength)
                    self.strength = strength
                self.met = met
                if met is not None:
                    self.route = []
                    self.goal = self.goal.copy()
                    self.goal[JAW] = max(0.0, met - GRIP_REACH)
                    self.arm.write(self.goal)
                    self.past.clear()
            except BusError as e:
                self._halt(f"Couldn't set the jaw's strength: {e}")

    def _halt(self, note):
        self.route, self.note, self.behind, self.met = [], note, 0.0, None
        self.goal = self.angles.copy()
        if self.torque:
            self.arm.write(self.goal)

    def stop(self):
        with self.lock:
            try:
                self._halt("Stopped: holding here.")
            except BusError:
                self.note = "STOP didn't get through: pull the 12 V plug if it's still moving."

    def _set(self, stops):
        self.route, self.pace, self.pushing = stops, 0.0, 0.0
        steps = [np.abs(b - a).max() for a, b in zip(stops, stops[1:])]
        self.ahead = [float(sum(steps[k:])) for k in range(len(stops))]

    def go(self, stops, speed=SPEED, watch=None):
        """Along these poses. watch: looks at every reading on the way, and can end the move. It runs in this thread."""
        with self.lock:
            self.speed, self.watch = speed, watch
            self._set([np.array(s, float) for s in stops])
            self.sent.clear()
            self.note = ""
            self.past.clear()       # settled() must see it still from here on

    def set_torque(self, on):
        with self.lock:
            self.route, self.met = [], None
            try:
                (self.arm.hold if on else self.arm.release)()
                self.torque, self.note = on, ""
                self.angles, self.loads = self.arm.read()
            except BusError as e:
                self.note = f"Couldn't change the motors: {e}"
            self.goal = np.clip(self.angles, self.arm.low, self.arm.high)

    def settled(self):
        with self.lock:
            q = np.array([a for _, a in self.past])
            return not self.lost and not self.route and len(q) > 3 and self.past[-1][0] - self.past[0][0] > 0.4 \
                and np.ptp(q, axis=0).max() < STILL


class Test:
    """What each key does. No window or camera here, so it can be tested."""

    def __init__(self, driver, reach, out=OUT, hover=HEIGHT, table=None, rest=None):
        self.driver, self.reach, self.out, self.hover = driver, reach, out, hover
        self.rest, self.why = Rest(rest), ""     # why: what's wrong with the picture, if anything
        self.tip = Fingertip()
        self.measure = hover != HEIGHT          # only there to be measured with a ruler: no nudging or saving
        self.table, self.typed = table, ""       # table: the file for the ruler's numbers, or None
        self.recent = deque()
        self.cube = self.camera = None       # as last seen steadily; kept while the arm hides it
        self.state = "looking"                  # looking, going, hovering, returning
        self.offset, self.height, self.back = np.zeros(2), hover, []
        self.along = 0.0
        self.sag, self.trims, self.steady = np.zeros(3), 0, False
        self.note, self.saved = "", False         # saved: this hover has been saved already

    def see(self, t, cube, camera, good):
        """A new picture. Only counts while the arm is out of the way."""
        if self.state != "looking":
            return
        if cube is None or not good:
            self.recent.clear()
            self.cube = None
            return
        self.recent.append((t, cube))
        while self.recent[0][0] < t - 2:
            self.recent.popleft()
        spots = np.array([c.grip for _, c in self.recent])
        middle = np.median(spots, axis=0)
        steady = len(spots) >= SEEN and t - self.recent[0][0] >= SEEN_FOR \
            and np.hypot(*(spots - middle).T).max() < AGREE
        if steady:
            self.cube = min((c for _, c in self.recent), key=lambda c: np.hypot(*(c.grip - middle)))
            self.camera = camera
        else:
            self.cube = None

    def motors(self):
        d = self.driver
        if d.torque and self.state in ("going", "hovering", "returning"):
            self.note = "It would drop onto the cube. Press B to go back first."
            return
        if d.torque:
            d.set_torque(False)
            self.state, self.back, self.note = "looking", [], "Motors off: the arm is limp."
            self.recent.clear()
            return
        if self.rest.choosing:          # R, then T: they mean here
            self.choose_rest()
            return
        past = past_limit(d.angles, self.reach.low, self.reach.high)
        if past:
            self.note = past
            return
        d.set_torque(True)
        self.note = "Motors on. Let go slowly."

    def go(self):
        if not self.driver.torque:
            self.note = "Turn the motors on first (T)."
        elif self.state != "looking":
            self.note = "Press B to go back first."
        elif self.cube is None:
            self.note = f"Can't see the cube. {self.why or 'Is the arm or a hand in the way? R = choose where the arm rests'}"
        else:
            self.reach.place_thing(self.cube.centre, self.cube.along)
            self.reach.place_phone(self.camera)
            self.offset, self.height, self.sag = np.zeros(2), self.hover, np.zeros(3)
            self.trims, self.steady, self.saved = 0, False, False
            try:
                self.along = self._square()
                goal = self._over(self.offset, self.height)
                stops = self.reach.route(self.driver.goal, goal)
            except CantReach as e:
                self.note = str(e)
                return
            self.back = stops[-2::-1]
            if self.rest.pose is not None:
                try:                # up the same way, then to where it rests
                    self.back = [stops[-2], *self.reach.route(stops[-2], self.rest.pose)[1:]]
                except CantReach:
                    pass
            self.driver.go(stops[1:])
            self.state, self.note = "going", ""

    def _square(self):
        """The cube's side to close across: the one that needs the least wrist roll."""
        ways, why = [], None
        for along in (self.cube.along, self.cube.along + np.pi / 2):
            try:
                ways.append((abs(self.reach.over(self.cube.grip, self.height, along)[ROLL]), along))
            except CantReach as e:
                why = e
        if not ways:
            raise why
        return min(ways)[1]

    def _over(self, offset, height):
        return self.reach.over(self.cube.grip + offset + self.sag[:2], height + self.sag[2], self.along)

    def trim(self):
        """It has stopped: if the joints say it sags, aim that much further."""
        want = np.array([*(self.cube.grip + self.offset), self.height])
        short = want - self.reach.tip(self.driver.angles)[0]
        sag = self.sag + short
        if np.abs(short).max() < TRIM_TO or self.trims == TRIMS or np.abs(sag).max() > TRIM_MOST:
            self.steady = True
            return
        before, self.sag = self.sag, sag
        try:
            goal = self._over(self.offset, self.height)
            if self.reach.blocked([self.driver.goal, goal]):
                raise CantReach
        except CantReach:
            self.sag, self.steady = before, True
            return
        self.trims += 1
        self.driver.go([goal])

    def nudge(self, move=(0, 0), up=0.0):
        if self.state != "hovering" or self.measure:
            return
        offset, height = self.offset + move, max(LOWEST, self.height + up)
        if np.hypot(*offset) > FURTHEST:
            self.note = f"That's {FURTHEST:.0f} mm already: check that no marker, the arm or the tripod has moved."
            return
        try:
            goal = self._over(offset, height)
        except CantReach as e:
            self.note = str(e)
            return
        why = self.reach.blocked([self.driver.goal, goal])
        if why:
            self.note = f"Not moved: it would touch the {why}."
            return
        self.offset, self.height, self.note = offset, height, ""
        self.trims, self.steady = 0, False
        self.driver.go([goal])

    def save(self):
        if self.state != "hovering":
            return
        if self.measure:
            self.ruler()
            return
        if not (self.steady and self.driver.settled()):
            self.note = "Wait until it stops moving, then press Enter."
            return
        tip = self.reach.tip(self.driver.angles)[0]
        tries = json.loads(self.out.read_text())["tries"] if self.out.exists() else []
        if self.saved and tries:
            tries.pop()             # Enter again over the same spot: the new one counts
        tries.append(dict(time=datetime.now().isoformat(timespec="seconds"), over="cube",
                          camera_mm=[round(float(v), 1) for v in self.cube.grip],
                          nudged_mm=[round(float(v), 1) for v in self.offset],
                          height_mm=float(self.height),
                          sag_mm=[round(float(v), 1) for v in self.sag],
                          joints_say_mm=[round(float(v), 1) for v in tip],
                          joints_deg=[round(float(v), 2) for v in np.degrees(self.driver.angles)],
                          goal_deg=[round(float(v), 2) for v in np.degrees(self.driver.goal)]))
        self.out.write_text(json.dumps(dict(
            about="aim_test.py: the arm was sent over camera_mm, and had to be moved by nudged_mm to be exactly "
                  "above it. x forward, y left. joints_say_mm: where the joints' own readings put the fingertips. "
                  "sag_mm: what the arm added by itself for its sag. Tries without 'over' were over the creeper's neck, "
                  "60 mm up, with no sag added",
            tries=tries), indent=2) + "\n")
        self.saved = True
        done = sum(t.get("over") == "cube" for t in tries)
        self.note = f"Saved {done} of {SPOTS}: it was {np.hypot(*self.offset):.0f} mm off. " + (
            "Press B, move the cube somewhere else, and do another." if done < SPOTS else "That's all of them. Press B.")

    def type(self, key):
        """A digit, a dot, or \b for the last one gone."""
        if self.state == "hovering" and self.table and self.steady:
            self.typed = self.typed[:-1] if key == "\b" else (self.typed + key)[:5]

    def ruler(self):
        """Enter: keep what the ruler says."""
        if not self.table or not self.steady:
            return
        try:
            says = float(self.typed)
        except ValueError:
            self.note = "Type the ruler's number in mm first."
            return
        self.typed = ""
        joints = self.tip(self.driver.angles)[0]
        if abs(says - joints[2]) > tables.ODD:
            self.note = f"{says:g} mm can't be right: the joints say about {joints[2]:.0f}. In mm, not cm? Type it again."
            return
        n = tables.add(self.reach.tip(self.driver.angles)[0][:2], joints[2], says, self.table)
        off = says - joints[2]
        self.note = f"Saved {n} of {max(n, tables.PLACES)}: it's {abs(off):.0f} mm {'lower' if off < 0 else 'higher'} than the joints say. " + (
            "Press B, and move the cube somewhere else." if n < tables.PLACES else "That's all of them. Press B.")

    def choose_rest(self):
        if self.state in ("going", "hovering", "returning"):
            self.note = "Press B to go back first."
            return
        self.state, self.back = "looking", []
        self.recent.clear()
        self.cube = None
        self.note = self.rest.press(self.driver, self.reach,
                                    lambda q: past_limit(q, self.reach.low, self.reach.high))

    def go_back(self):
        self.typed = ""
        if self.state == "looking" and self.driver.torque and self.rest.away(self.driver.goal):
            try:
                self.driver.go(self.reach.route(self.driver.goal, self.rest.pose)[1:])
                self.state, self.note = "returning", ""
            except CantReach as e:
                self.note = str(e)
            return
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
        elif self.state == "hovering" and not self.steady and d.settled():
            self.trim()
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
        if self.state == "hovering" and not self.steady:
            return "Steadying itself...", YELLOW
        if self.state == "hovering" and self.table:
            return f"MEASURE: table to the tip of the finger. Type it in mm, then Enter: {self.typed}_", GREEN
        if self.state == "hovering" and self.measure:
            return f"MEASURE NOW: table to the tip of the finger. Should be about {self.hover - 3:.0f} mm. Then press B", GREEN
        if self.state == "hovering":
            return "Arrows: put the fingertips over the middle of the cube. L = lower. Then Enter", GREEN
        if not self.driver.torque:
            return "Motors off. Hold the arm up out of the way, then press T", WHITE
        if self.cube is None:
            go = "B = go to where it rests, " if self.rest.away(self.driver.goal) else ""
            return f"Looking for the cube... {go}R = choose where it rests", YELLOW
        return "Ready. Hands clear, then G = go", GREEN


def draw_cube(out, cube, table, shape, scale):
    """The patch it was found from, its top, and a cross on the middle of the top."""
    camera, a = camera_position(table, shape), cube.corners
    top = np.vstack([a, (a + np.roll(a, -1, axis=0)) / 2])
    seen, top = ((table.pixel(p) * scale).round().astype(int) for p in (cube.outline, lifted(top, CUBE, camera)))
    cv2.polylines(out, [seen], True, YELLOW, 1, cv2.LINE_AA)
    cv2.polylines(out, [top[:4]], True, RED, 2, cv2.LINE_AA)
    for k in (4, 5):
        cv2.line(out, top[k].tolist(), top[k + 2].tolist(), RED, 1, cv2.LINE_AA)


def the_cube(blocks):
    """The cube, if there's exactly one."""
    cubes = [b for b in blocks if b.kind == "cube"]
    return cubes[0] if len(cubes) == 1 else None


def lines(img, rows):
    """Write (text, colour) rows down the left side, wrapped to the picture's width."""
    y = 72
    for text, colour in rows:
        for line in textwrap.wrap(text, max(20, img.shape[1] // 13)):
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
    ap.add_argument("--height", type=float, default=HEIGHT, metavar="MM",
                    help="hover with the fingertips this far above the table, to check with a ruler (default %(default)s)")
    ap.add_argument("--table", action="store_true", help="measure the table's height by ruler, at a few places, for pick.py")
    args = ap.parse_args()
    if args.table and args.height == HEIGHT:
        args.height = 60.0
    if not HEIGHT <= args.height <= 100:
        ap.error(f"--height must be {HEIGHT} to 100")
    from real_arm import RealArm
    finder = MarkerFinder()
    with PhoneCamera(port=PORT) as cam:
        try:
            arm = RealArm(args.port)
            arm.configure()
            if not ask_rest(arm):
                arm.close()
                return
            driver = Driver(arm)
        except BusError as e:
            sys.exit(f"ERROR: {e}")
        test = Test(driver, Reach(arm.low, arm.high, thing="cube", box=CUBE_BOX), hover=args.height,
                    table=tables.TABLE if args.table else None, rest=REST)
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
            test.why = "" if good else f"{cam.status}."
            good = seen is not None and (good or len(found) == 3)
            test.see(time.monotonic(), the_cube(find_blocks(new, seen)) if seen else None,
                     camera_position(seen, new.shape) if seen else None, good)
        test.tick()
        if picture is not None:
            shown = draw(picture, finder, found, table, None, room, test.cube, "cube", draw_cube)
            rows = [test.headline(), (test.note, WHITE)]
            if test.state == "hovering":
                rows.append((f"nudged {where(*test.offset)}, fingertips {test.height:.0f} mm above the table by the joints", WHITE))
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
        if code in keys and table is not None and test.cube is not None:
            test.nudge(move=NUDGE * picture_way(table, test.cube.grip, *keys[code]))
        elif code == 32:
            test.stop()
        elif code == 13:
            test.save()
        elif code == 8 or chr(code & 255) in "0123456789." and 0 < code < 256:
            test.type(chr(code))
        elif 0 < code < 256:
            if chr(code).lower() == "g" and test.cube is None and picture is not None:      # to see why, later
                (HERE / "pictures").mkdir(exist_ok=True)
                cv2.imwrite(str(HERE / "pictures" / "cant_see.jpg"), picture)
            act = {"t": test.motors, "g": test.go, "b": test.go_back, "r": test.choose_rest, "h": lambda: test.nudge(up=NUDGE_UP),
                   "l": lambda: test.nudge(up=-NUDGE_UP)}.get(chr(code).lower())
            if act:
                act()


if __name__ == "__main__":
    main()
