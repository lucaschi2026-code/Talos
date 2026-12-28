"""Grab the cube the camera sees and set it down somewhere else. Or go everywhere, and learn how far off the camera is.

    control\\run.bat ..\\cv\\pick.py --port COM3

Close the other camera and drive windows first. Only the green cube on the table. It asks where the arm
should rest first. Nothing moves until you press a key:

    T        motors on / off. Off makes the arm go limp: HOLD IT FIRST
    click    where to put the cube: draws a square there. Nothing moves yet
    G        grab the cube and put it on that square, or on the next spot if you haven't clicked
    A        all: go to every spot, and measure at each how far off the camera's aim is
    Space    STOP: hold exactly where it is. The gripper stops squeezing too
    B        after a stop: go back to where it rests, or where it started if you never chose a place
    R        choose where it rests: hold the arm, R twice, put it there by hand, R once more
    Esc      quit. The arm keeps holding; press T before quitting to let it go limp

How the aim gets measured, with A: after setting the cube down, the gripper turns a quarter and squeezes it once
more. A squeeze pushes the cube flat against the fixed finger, so two squeezes tell the arm exactly
where the cube is in its own joints' terms, whatever the camera thinks. Then the arm gets out of the
way and the camera looks. The difference goes in cv/placed.json, and the next grabs use it.

The jaw closes slowly, stops as soon as it meets the cube, and holds on with about a seventh of its strength.

It stays off the table: it grabs with the fingers 9 mm above it, and never goes under 3 mm. The table's height
comes from aim_test.py --table, and it won't grab before that's done. It comes down in small steps, and if two
steps don't bring it lower, it has touched something and goes back up.
"""

import argparse
import json
import sys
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
from aim_test import AGREE, CLEAR, LOST, SEEN, SEEN_FOR, Driver, draw_cube, lines, the_cube  # noqa: E402
from ask_rest import ask_rest  # noqa: E402
from bus import BusError  # noqa: E402
from find_blocks import SHAPES, find_blocks, placed  # noqa: E402
from find_object import AREA  # noqa: E402
from find_markers import MarkerFinder  # noqa: E402
from find_object import camera_position  # noqa: E402
from joints import TORQUE_LIMIT  # noqa: E402
from phone_camera import PORT, PhoneCamera  # noqa: E402
from reach import CUBE_BOX, ELBOW, FLEX, JAW, PAN, ROLL, SHOULDER, CantReach, Reach  # noqa: E402
from rest import REST, Rest, past_limit  # noqa: E402
from table import TABLE, NotMeasured, measured  # noqa: E402
from touch_markers import Fingertip  # noqa: E402
from see_markers import GREEN, RED, WHITE, YELLOW, draw, screen_room, summary, waiting  # noqa: E402

OUT = HERE / "placed.json"
SHORT = HERE / "short.json"     # how far short the arm lands, by reach: from learn_aim.py
WINDOW = "Talos: grab and place"
CRUISE, SLOW, OPENING, CLOSING = np.radians([45, 8, 40, 12])    # rad/s for the fastest joint: up high, near the
                                # table, the jaw. At 60 up high it'd hit something in its way twice as hard as at 30,
                                # and at 45 a third harder, for 1 s more a block (2026-12-26, in simulation)
FASTEST = 1000                  # counts/s, 88 deg/s: what the servos may do. They have to be able to catch up
SIDE = 25.0                     # mm: the cube
FACE = 0.5                      # mm: the fixed finger's face is this far behind the fingertips' middle
OPEN = np.radians(60)           # the moving finger is then above the cube's top, so it can't land on it
ROOM = 12.0                     # mm left between the fixed finger and the cube on the way down, for bad aim
ROOM_KNOWN = 6.0                # mm, when the arm put it there itself
BACK_OFF = 5.0                  # mm the fixed finger steps back after letting go, so it doesn't drag the cube up
HOVER = 60.0                    # mm: fingertips above the table
NEAR = 34.0                     # mm: from here down it feels for the table
DROP, LAND, BRAKE = 70.0, 10.0, 80.0    # mm/s of the fingertips on the way down: at most, and at the bottom; mm/s^2: how it slows
BEFORE = 10.0                   # mm above NEAR where it notes how long the fingertips take to follow
STEP = 3.0                      # mm between the poses on the way down, to keep it straight
FELT = 6.0                      # mm: told to go down this much ... Joints that stick stay behind for up to 4
LOW = 12.0                      # mm: the tip point above the table when it grabs. The finger's edge reaches 3 mm below
                                # that point
LOWER = 9.0                     # mm: the same for the second try, if the jaw closed on nothing
TOUCH = 3.0                     # mm: fingertips this much higher than they should be ...
STUCK = 1.0                     # mm: ... and moved less than this meanwhile: they're on something
HELD = np.radians([14, 50])     # jaw angle with the cube in it
ON_TOP, OVER = np.radians(31), 7.0      # stopping before this, the moving finger came down on the cube's top instead of
                                # beside it: the real one holds at 18 to 24 deg (2026-12-26). Then it goes this many mm over
HOLDING, CLOSES, OPENS = 15, 15, 20     # % of its strength the jaw's motor may use. 10 % is about 5 N at the
                                # fingertips; the cube weighs 0.1 to 0.2 N
STOPPED, STOPPED_FOR = np.radians(0.3), 0.12    # the jaw moving less than this in this many s has met something
FREELY, PUSHES = np.radians([40, 30])   # rad/s: the jaw closes this fast until it could meet the cube, and then this fast
                                # while it only pushes it towards the fixed finger. That takes almost no force
MEETS, SQUEEZES = np.radians([46, 34])  # jaw angle where it could meet a cube that's 8 mm off, and where it starts to
                                # squeeze it. From there on it's CLOSING, so it isn't squeezed harder than that gives
RIDES, FROM = 3.5, np.radians(42)       # mm, rad: the fingertips going up this much while the jaw closes, from there on, means it's
                                # pressing down on the block's top. In a good grip they rise 1 mm, or 3 if it leans (in simulation)
EMPTY = np.radians(3)           # the jaw closing to less than this means there's nothing in it
SLIPPED = np.radians(3)         # the jaw closing this much further than where it met the cube means it's gone
NEARLY, NEARLY_FOR = 0.5, 0.1    # mm, s: fingertips going up or down less than this in this long have about stopped
TRAILS, FOLLOW = 0.2, 0.3       # s: the joints follow at most about this late; a small move takes at least this long
GOOD = 1.5                      # mm: at the bottom, this close to the height it should be is fine
SAG_MOST = 14.0                 # mm: it makes up for no more sag than this
CALM, CALM_FOR = 1.0, 0.1       # mm, s: moving less than this in this long, the fingertips are where they'll stay, to a mm
CLOSE_BY = 3.0                  # mm: this near its place sideways it can come down, if it knows how low it'll hang
FIRST_GUESS = 5.0               # mm: the arm lands about this much short, from the tries by eye (cv/aim.json)
NEARBY = 70.0                   # mm: how far one measured miss says something about its surroundings
BY_EYE = 0.3                    # how much a try by eye counts, against 1 for a measured one
FAR_OFF = 30.0                  # mm: a bigger miss than this can't be right
NEAREST, FARTHEST = 130.0, 250.0        # mm of reach where it may be put: the table is measured to 280
RISE = 50.0                     # mm/s of the fingertips on the way up, at most: faster, and what's in the jaw can slide out
LIFTING = np.radians(30)        # rad/s: with a block, off the table ...
EASY, RISEN = np.radians(15), 10.0      # rad/s, mm: ... but only this fast until the fingertips have come up this much.
                                # The block tips flat against the finger then, and the jaw closes too slowly to keep up
                                # with more: from 22 deg/s a standing bar can slide out (2026-12-26, in simulation)
RISING = 55.0                   # mm/s of the fingertips: and never faster than this
GENTLY = 15.0                   # mm/s: ... and no faster than this either, so long. It's the height that counts: a lift without detours goes
                                # up 4 times as fast at 15 deg/s as one that leans to and fro, and then bars slide out (2026-12-27, the same)
STRAIGHT = 30.0                 # mm: it's told to lift a block straight up this much before anything else. It's off the table by then,
                                # however far the lifting joints trail behind
ONTO = 0.2                      # s: how gradually one move turns into the next
LIFTERS = [SHOULDER, ELBOW, FLEX]
GRID, EVERY = 0.03, 10.0        # s between the poses of a move, mm between those it goes straight up by
PUSH_ON, STAYS = 0.3, np.radians(2)     # s, rad: then the jaw is told to close on for this long. If it moves less than this,
                                # there's still something in it: a tilted block that has gone flat can be 7 deg
HANGS = 10.0                    # mm: on the way it stays this much higher over other things, as it may hang low
FREE, WIDE = np.radians([12, 52])       # rad: how far the jaw opens before what was in it is free, and how wide to leave with
TICK = 0.02                     # s between the steps of the job
IN_VIEW = 25.0                  # mm inside the edge of where the camera looks for it
LOOKING, OUT_FOR = "Looking where it ended up", 0.3     # s: the picture is a little late, so the arm has to be gone this long
THERE = 5.0                     # mm: closer to where it already is than this and there's nothing to do
SPOTS = [(r * np.cos(np.radians(a)), r * np.sin(np.radians(a))) for r, a in
         ((195, 0), (180, 28), (215, 16), (170, 48), (220, -8), (175, -22), (205, 38), (190, -32))]


def unit(a):
    return np.array([np.cos(a), np.sin(a)])


class Aim:
    """Turns where the camera sees the cube into where the arm must go, from the misses measured so far."""

    def __init__(self, path=OUT, by_eye=None, short=None):
        """short: learn_aim.py's curve. Misses from before that don't count any more: the arm has changed since."""
        self.path = path
        self.short = json.loads(short.read_text()) if short and short.exists() else None
        self.tries = json.loads(path.read_text())["tries"] if path and path.exists() else []
        self.by_eye = json.loads(by_eye.read_text())["tries"] if by_eye and by_eye.exists() else []

    def miss(self, seen):
        seen, since = np.asarray(seen, float), self.short["time"] if self.short else ""
        total, weights = 0.2 * self._out(seen), 0.2
        for t, arm, count in [(t, t["arm_mm"], 1) for t in self.tries] + \
                             [(t, t["joints_say_mm"][:2], BY_EYE) for t in self.by_eye]:
            if t.get("time", "9") < since:
                continue
            w, extra = count * np.exp(-np.sum((seen - t["camera_mm"]) ** 2) / (2 * NEARBY ** 2)), np.array(arm) - t["camera_mm"]
            if self.short:              # only what the curve doesn't know yet
                extra = extra - self._out(np.array(t["camera_mm"])) + self._out(seen)
            total, weights = total + w * extra, weights + w
        return total / weights

    def _out(self, seen):
        """How much further the arm has to go there, as far as learn_aim.py knows: out, by the reach, and to its left, by which
        way that is."""
        r, way = float(np.hypot(*seen)), float(np.degrees(np.arctan2(seen[1], seen[0])))
        out = seen / max(r, 1.0)
        if not self.short:
            return out * FIRST_GUESS
        aside = np.interp(way, *self.short["aside"]) if "aside" in self.short else 0.0
        return out * np.interp(r, self.short["seen_mm"], self.short["short_mm"]) + np.array([-out[1], out[0]]) * aside

    def add(self, seen, really, **more):
        """Remember a measured miss. Returns how far off the aim would have been there, mm, before knowing it."""
        off = float(np.hypot(*(seen + self.miss(seen) - really)))
        self.tries.append(dict(time=datetime.now().isoformat(timespec="seconds"),
                               camera_mm=[round(float(v), 1) for v in seen],
                               arm_mm=[round(float(v), 1) for v in really], would_miss_mm=round(off, 1), **more))
        if self.path:
            self.path.write_text(json.dumps(dict(
                about="pick.py: the camera saw the cube at camera_mm, and the arm's joints say it was at arm_mm. "
                      "x forward, y left. would_miss_mm: how far off the arm would have been, going by the tries before",
                tries=self.tries), indent=2) + "\n")
        return off


class Unsure(Exception):
    """It holds something, but not as expected: stop, and keep holding it."""
    def __init__(self, met):
        self.met = met
        super().__init__(f"Holding something, but the jaw is at {np.degrees(met):.0f} deg, not about 27. "
                         "It won't let go until you press B.")


class Trouble(Exception):
    """Something didn't go as planned. The message is for the screen."""


class Pick:
    """The whole job, as a generator that waits with `yield`. No window or camera here, so it can be tested."""

    def __init__(self, driver, reach, aim, table=lambda xy: 0.0, rest=None):
        """table: its height as f(xy), or a message saying why that isn't known."""
        self.driver, self.reach, self.aim, self.table = driver, reach, aim, table
        self.rest, self.lowest, lowest = Rest(rest), Fingertip(), Fingertip()      # one for each thread
        if callable(table):
            asking = threading.Lock()

            def guard(q):               # the driver's thread asks all the time, and the job now and then
                with asking:
                    p = lowest(q)[0]
                return p[2] - table(p)
            driver.guard = guard
        self.recent, self.cube, self.camera = deque(), None, None
        self.state, self.job, self.doing, self.note = "ready", None, "", ""      # ready, working, stopped
        self.home, self.sag, self.done, self.now = None, np.zeros(3), 0, 0.0
        self.hung, self.guessed = None, False   # where it last came down, and the sag there; whether self.sag comes from that
        self.touch, self.sag_most, self.slipped = TOUCH, SAG_MOST, SLIPPED
        self.floor = 0.0                        # mm above the table that heights count from
        self.target = None                      # where the user clicked, as the camera sees it, mm
        self.log = lambda text: None            # what it feels, for working out what went wrong

    # ------------------------------------------------------------------ keys and pictures

    def see(self, t, cube, camera, good):
        """A new picture. The cube counts once it has been in the same place for a moment."""
        self.now = t
        if cube is None or not good:
            self.recent.clear()
            self.cube = None
            return
        self.recent.append((t, cube))
        while self.recent[0][0] < t - 2:
            self.recent.popleft()
        spots = np.array([c.centre for _, c in self.recent])
        middle = np.median(spots, axis=0)
        steady = len(spots) >= SEEN and t - self.recent[0][0] >= SEEN_FOR and np.hypot(*(spots - middle).T).max() < AGREE
        self.cube = min((c for _, c in self.recent), key=lambda c: np.hypot(*(c.centre - middle))) if steady else None
        self.camera = camera

    def motors(self):
        d = self.driver
        if d.torque and self.state == "working":
            self.note = "Press Space to stop it first."
            return
        if d.torque:
            d.set_torque(False)
            self.state, self.job, self.home, self.note = "ready", None, None, "Motors off: the arm is limp."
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

    def put_at(self, seen):
        """A click: put the cube there next. Only marks it, G starts."""
        if self.state == "working":
            return
        if not callable(self.table):
            self.note = self.table
            return
        seen = np.asarray(seen, float)
        why = self._cant_put(seen)
        self.target = None if why else seen
        self.note = why or "The cube goes on the yellow square. Click somewhere else to change it."

    def _cant_put(self, seen):
        """Why the cube can't go there, or None."""
        spot = seen + self.aim.miss(seen)
        r = float(np.hypot(*spot))
        if r > FARTHEST:
            return f"Too far out: that's {r:.0f} mm from the arm, and {FARTHEST:.0f} is the most. Click closer in."
        if r < NEAREST:
            return f"Too close: that's {r:.0f} mm from the arm, and {NEAREST:.0f} is the least. Click further out."
        if any(not a + IN_VIEW < v < b - IN_VIEW for v, (a, b) in zip(seen, AREA)):
            return "The camera doesn't look for the cube there. Click nearer the middle."
        try:
            self._ways(spot, np.arctan2(spot[1], spot[0]), 0.0)
        except CantReach as e:
            return f"{e} Click somewhere else."
        return None

    def start(self, times=1, measure=True):
        """measure: squeeze it once more after setting it down, to learn how far off the camera is there."""
        if not callable(self.table):
            self.note = self.table
        elif not self.driver.torque:
            self.note = "Turn the motors on first (T)."
        elif self.state == "stopped":
            self.note = "Press B to go back first."
        elif self.state == "working":
            pass
        elif self.cube is None:
            self.note = "Can't see the cube steadily yet. Keep the arm and your hands out of the way."
        elif not measure and self.target is not None and np.hypot(*(self.cube.centre - self.target)) < THERE:
            self.note = "The cube is already there. Click somewhere else."
        else:
            self.reach.place_phone(self.camera)
            self.home = self.driver.goal.copy() if self.rest.pose is None else self.rest.pose.copy()
            self.sag = np.zeros(3)
            self.state, self.job, self.note = "working", self._rounds(self.cube, times, measure), ""

    def stop(self, note="Stopped: holding here."):
        self.driver.stop()
        if self.state == "working":
            self.state, self.job = "stopped", None
        self.note, self.driver.note = note, ""

    def choose_rest(self):
        if self.state == "working":
            self.note = "Press Space to stop it first."
        elif self.driver.met is not None or self.state == "stopped" and self.home is not None:
            self.note = "Press B to go back first."
        else:
            self.state, self.home, self.cube = "ready", None, None
            self.recent.clear()
            self.note = self.rest.press(self.driver, self.reach,
                                        lambda q: past_limit(q, self.reach.low, self.reach.high))

    def go_back(self):
        if self.state == "ready" and self.driver.torque and self.rest.away(self.driver.goal):
            self.home = self.rest.pose.copy()
            self.state, self.job, self.note = "working", self._home(), ""
            return
        if self.state == "stopped" and self.home is not None and self.driver.torque:
            self.state, self.job, self.note = "working", self._home(), ""

    def tick(self):
        """Follow the driver, and take the job a step further."""
        d = self.driver
        if d.note and not self._carry_on(d.note):
            self.note, d.note = d.note, ""
            if self.state == "working":
                self.state, self.job = "stopped", None
        if self.job is None:
            return
        try:
            self._step()
        except StopIteration:
            self.state, self.job, self.doing = "ready", None, ""
        except (Trouble, Unsure, CantReach) as e:
            self.stop(str(e))
            if isinstance(e, Unsure):
                self.driver.grip(e.met, HOLDING)        # stopping eases the jaw off; this keeps it holding

    def _step(self):
        next(self.job)

    def _carry_on(self, note):
        """Whether the job can deal with what the driver says itself."""
        return False

    def headline(self):
        """(what to do now, colour)"""
        if self.driver.lost >= LOST:
            return "The arm isn't answering: check the 12 V plug and the USB cable", RED
        if self.state == "working":
            return f"{self.doing}. Space = STOP", YELLOW
        if self.state == "stopped":
            return "Stopped. B = go back, or T = motors off (hold the arm)", YELLOW
        if not self.driver.torque:
            return "Motors off. Hold the arm up out of the way, then press T", WHITE
        if self.cube is None:
            go = "B = go to where it rests, " if self.rest.away(self.driver.goal) else ""
            return f"Looking for the cube... {go}R = choose where it rests", YELLOW
        if self.target is not None:
            return "Ready. Hands clear, then G = put it on the yellow square", GREEN
        return "Ready. Click where to put it. Or G = next spot, A = all spots", GREEN

    # ------------------------------------------------------------------ moving

    def _move(self, stops, speed=CRUISE, watch=None, stop=True):
        """stop=False: it doesn't wait for the arm to come to rest, so the next move follows right on."""
        yield from self._no_note()
        self.driver.go(stops, speed, watch)
        yield
        if not stop:
            while self.driver.route or self.driver.note:        # a note: it stopped by itself, and tick() deals with that
                yield
            return
        while not self.driver.settled():
            yield
        d = self.driver
        (tip, _, _), (goal, _, _) = self.reach.tip(d.angles), self.reach.tip(d.goal)
        self.log(f"tip {tip.round(1)} told {goal.round(1)} jaw {np.degrees(d.angles[JAW]):.0f} sag {self.sag.round(1)} "
                 f"loads {np.round(d.loads).astype(int)}")

    def _pose(self, xy, height, opens, jaw):
        """Fingertips at xy, `height` mm above the table there, allowing for the sag found so far."""
        return self.reach.at(np.asarray(xy) + self.sag[:2], self.table(xy) + self.floor + height + self.sag[2], opens, jaw)

    def _short(self, xy, height):
        """How far the joints say the fingertips are from there, mm."""
        return np.array([*xy, self.table(xy) + self.floor + height]) - self.reach.tip(self.driver.angles)[0]

    def _no_note(self):
        """If the driver has just stopped by itself, let tick() see why, before the next move wipes that out."""
        while self.driver.note:
            yield

    def _travel(self, goal, stop=True):
        """Straight there if that stays up high, or folded up and round."""
        now = self.driver.goal.copy()
        high = min(self.reach.tip(now + (goal - now) * k)[0][2] for k in np.linspace(0, 1, 20)) > HOVER - 12
        stops = [now, goal] if high and self.reach.blocked([now, goal]) is None else self.reach.route(now, goal)
        yield from self._move(stops[1:], stop=stop)

    def _hover(self, xy, opens, jaw, height=HOVER):
        """Go above a place, and see how far off it hangs there. The way down makes up for that, so it needn't stop here."""
        yield from self._travel(self._pose(xy, height, opens, jaw), stop=False)
        axes = 2 if self.guessed else 3         # it may still be coming down if it knows how low it'll hang

        def close_by():
            return self.guessed and np.hypot(*self._short(xy, height)[:2]) < CLOSE_BY

        while not close_by() and not self._calm(axes):
            yield
        if close_by():
            return
        short = self._short(xy, height) * (np.arange(3) < axes)
        self.log(f"above it, {short.round(1)} off with sag {self.sag.round(1)}")
        if np.abs(self.sag + short).max() < self.sag_most:
            self.sag = self.sag + short

    def _calm(self, axes):
        """Do the fingertips hardly move any more? Only sideways, if axes is 2."""
        with self.driver.lock:
            past = list(self.driver.past)
        then = [q for t, q in past if t <= past[-1][0] - CALM_FOR]
        return bool(then) and np.abs(self.reach.tip(past[-1][1])[0] - self.reach.tip(then[-1])[0])[:axes].max() < CALM

    def _guess(self, xy):
        """How far off it will hang there, going by the last place it came down: lower with the square of the reach."""
        if self.hung is None:
            return np.zeros(3)
        was, sag = self.hung
        turn, grows = np.arctan2(xy[1], xy[0]) - np.arctan2(was[1], was[0]), (np.hypot(*xy) / np.hypot(*was)) ** 2
        c, s = np.cos(turn), np.sin(turn)
        return np.array([c * sag[0] - s * sag[1], s * sag[0] + c * sag[1], min(grows * sag[2], self.sag_most)])

    def _down(self, xy, opens, jaw, low, settle=True, high=HOVER):
        """Come down until it's `low`, or touches. Returns the height it got to, and whether it touched.
        settle=False is for setting something down: it can't be put right at the bottom, so that's done just above it. high: where it is now."""
        if not settle:
            if high > NEAR:
                yield from self._move(self._lowering(xy, opens, jaw), CRUISE / 2, stop=False)
                high = NEAR
            while not self._calm(3):
                yield
            short = self._short(xy, NEAR)
            if np.abs(self.sag + short).max() < self.sag_most:
                self.sag = self.sag + short
        told, touched = yield from self._glide(xy, opens, jaw, high, low, NEAR, self.touch)
        if touched:
            return low - self._short(xy, low)[2], True
        if not settle and self._short(xy, low)[2] < -self.touch:
            return low - self._short(xy, low)[2], True
        if told > low:                              # it sagged on the way and is there already
            self.sag = self.sag + (0, 0, told - low)
        if settle and (yield from self._settle_at(xy, low, opens, jaw)):
            self.log("touching something: pushing down does nothing")
            return low - self._short(xy, low)[2], True
        return low, False

    def _lowering(self, xy, opens, jaw):
        """Poses from HOVER straight down to where it starts to feel for the table."""
        return [self._pose(xy, h, opens, jaw) for h in np.append(np.arange(HOVER - 5, NEAR, -5.0), NEAR)]

    def _glide(self, xy, opens, jaw, high, low, near, touch):
        """Down from `high` to `low` in one go, slower and slower, and from `near` on feeling for anything in the way.
        It's on something when the fingertips stay behind by `touch` mm more than they did just above `near`, and
        hardly move any more. Returns (the height it was told last, whether it touched)."""
        sag, d, high_up = self.sag[2], self.driver, self.reach.tip_height
        ground = self.table(xy) + self.floor + sag
        path, before, end = deque(), [], {"told": low, "touched": False}

        def watch(q, goal):         # in the driver's thread, 50 times a second: that's why it needn't stop to feel
            t, now, told = d.past[-1][0], high_up(q) - ground + sag, high_up(goal) - ground
            pace = min(DROP, np.sqrt(LAND ** 2 + 2 * BRAKE * max(0.0, told - low))) if told > low + 0.5 else 0.0
            d.speed = min(CRUISE, turn[-len(d.route)] * pace)       # 0: at the bottom, it waits there and still feels
            if path and told >= path[-1][1] and d.guard and d.guard(q) < CLEAR:
                return d._back_up()         # shoved down while it waits: the driver itself only looks at this on the way down
            late = np.median(before) if before else TRAILS
            should = next((p[1] for p in reversed(path) if p[0] <= t - late), told)     # where it'd be if nothing's in the way
            path.append((t, told, now, should, goal))
            if told > near:
                if told < near + BEFORE:        # how long ago it was told to be where it is now
                    before.append(t - next((p[0] for p in path if p[1] <= now), t))
                return None
            was = next((p[2] for p in reversed(path) if p[3] >= should + FELT), None)
            if was is not None and now - should > touch and was - now < STUCK:
                _, told, *_, back = next((p for p in reversed(path) if p[1] >= now), path[0])       # stop pressing
                end.update(told=told, touched=True)
                return back
            if low - GOOD < now < low + 0.5 < told:          # lower than that, something shoves it: then the guard backs it up
                end["told"] = told
                return goal
            if should <= low + 0.5 and next(p[2] for p in reversed(path) if p[0] <= t - NEARLY_FOR) - now < NEARLY:
                return d.route[-1]
            return None

        stops = [self._pose(xy, h, opens, jaw) for h in np.append(np.arange(high - STEP, low, -STEP), low)]
        turn = np.abs(np.diff([d.goal, *stops], axis=0))[:, :JAW].max(axis=1) / STEP      # rad per mm, for each stretch
        if len(turn) > 2:
            turn[0], turn[-1] = turn[1], turn[-2]       # not always a whole step
        yield from self._move(stops, SLOW, watch, stop=False)
        if end["touched"]:
            self.log(f"touching something {end['told'] - self._short(xy, end['told'])[2]:.1f} mm up")
        return end["told"], end["touched"]

    def _caught_up(self):
        """Wait until the fingertips have followed the last small move, and hardly go up or down any more."""
        d, high_up = self.driver, self.reach.tip_height
        while True:
            with d.lock:
                past = list(d.past)
            if len(past) > 3 and past[-1][0] - past[0][0] > FOLLOW:
                before = next(q for t, q in reversed(past) if t <= past[-1][0] - NEARLY_FOR)
                if abs(high_up(before) - high_up(past[-1][1])) < NEARLY:
                    return
            yield

    def _settle_at(self, xy, height, opens, jaw):
        """Near the table the joints sag and stick differently than up high: put the fingertips right where they belong.
        Returns whether they're on something: then pushing down does nothing."""
        was, start, pushed = self.sag, self._short(xy, height)[2], 0.0
        for _ in range(3):
            short = self._short(xy, height)
            if abs(short[2]) < GOOD or np.abs(self.sag + short).max() > self.sag_most:
                break
            push = min(0.6, 0.7 * self.touch / abs(short[2])) * short     # not all at once: a sticky joint lets go with a jump,
            self.sag = self.sag + push                              # and if it's the table, this is what presses on it
            yield from self._move([self._pose(xy, height, opens, jaw)], SLOW, stop=False)
            yield from self._caught_up()
            pushed, went = pushed - push[2], self._short(xy, height)[2] - start
            if pushed > 1.2 * self.touch and went < STUCK:
                self.sag = was
                return True
        return False

    def _up(self, xy, opens, jaw, since, speed=CRUISE / 2):
        stops = [self._pose(xy, h, opens, jaw) for h in np.arange(since + 5, HOVER, 5.0)] + [self._pose(xy, HOVER, opens, jaw)]
        yield from self._move(stops, min(speed, RISE * self._per_mm(stops)))

    @staticmethod
    def _per_mm(stops):
        """How far the fastest joint goes for each mm up, rad, for stops 5 mm apart."""
        return np.abs(stops[1] - stops[0])[:JAW].max() / 5 if len(stops) > 2 else np.inf

    def _rise(self, xy, low, high, opens, jaw):
        """Poses straight up from there, as far as it can."""
        poses = []
        try:
            for h in np.append(np.arange(low + EVERY, high - EVERY / 2, EVERY), high):
                poses.append(self._pose(xy, h, opens, jaw))
        except CantReach:
            pass
        return poses

    def _sweep(self, rise, goal, lifting, empty=False):
        """One flowing move from rise[0] to goal: a bit straight up along `rise`, then the lifting joints go on to goal while
        the others turn there, as soon as that's clear of everything. It takes the quickest that is. Returns (poses,
        rad/s towards each). empty: with nothing in the jaw, so it may go faster.
        lifting=False: the other way, from goal down to rise[0], with an empty jaw. Raises CantReach."""
        rise, goal = np.array(rise), np.array(goal)
        held = lifting and not empty
        joints, fast = slice(0, JAW if held else None), LIFTING if held else CRUISE
        up = np.append(0, np.cumsum(np.abs(np.diff(rise, axis=0))[:, joints].max(axis=1))) / fast      # s, like the rest
        n, ways = int(ONTO / GRID) // 2, []

        def rounded(q):
            """Its corners, over ONTO s."""
            return np.array([np.convolve(np.pad(c, n, "edge"), np.ones(2 * n + 1) / (2 * n + 1), "valid") for c in q.T]).T

        for k in range(min(int(STRAIGHT / EVERY), len(rise) - 1) if lifting else 1, len(rise)):
            there = up[k] + np.abs(goal - rise[k])[LIFTERS].max() / fast
            far = max(np.abs(goal - rise[k])[[PAN, ROLL] if held else [PAN, ROLL, JAW]].max(), 1e-6)
            t = np.arange(0, there + far / LIFTING + 1, GRID)
            to = np.where(np.isin(np.arange(6), LIFTERS), goal, rise[k])
            lift = np.array([np.interp(t, [*up[:k + 1], there], [*rise[:k + 1, j], to[j]]) for j in range(6)]).T
            off = slow = 0.0
            if lifting:         # s: when it's off the table, and when it's up high. Until then nothing goes at CRUISE
                high = np.array([self.reach.tip_height(q) for q in rounded(lift)[:int(there / GRID) + 1]])
                off, slow = (t[np.argmax(high > high[0] + h)] if high.max() > high[0] + h else there for h in (STRAIGHT, HOVER - LOW))
                slow = slow if held else 0.0
                off += ONTO / 2         # so by then it is off the table too, even with the lifting joints LATE
            for leave in np.arange(off, max(off, up[-1]) + 0.1, 0.1):
                turned = LIFTING * np.clip(np.minimum(t, slow) - leave, 0, None) + CRUISE * np.clip(t - max(slow, leave), 0, None)
                took = max(there, t[np.argmax(turned >= far)])
                ways.append((round(took, 1), -leave, k, lift[t < took + ONTO + GRID], np.outer(np.minimum(turned / far, 1), goal - to)))
        for _, _, _, lift, turned in sorted(ways, key=lambda w: w[:3]):         # if it's all the same, straight up for longer
            stops = rounded(lift + turned[:len(lift)])
            stops[0], stops[-1] = rise[0], goal
            if not lifting:
                stops = stops[::-1]
            step = np.abs(np.diff(stops, axis=0))[:, joints].max(axis=1)
            took = np.maximum(step / CRUISE, GRID)
            if self.reach.clear(stops, np.append(0, np.cumsum(took))):
                return stops[1:][step > 1e-4], (step / took)[step > 1e-4]
        raise CantReach("There's no clear way.")

    def _along(self, stops, speeds, gently=False):
        """Go there without stopping. gently: until the block is off the table. Returns whether it slid out before that."""
        d, high_up, slid = self.driver, self.reach.tip_height, False
        start, slow = high_up(d.angles), speeds
        if gently:
            up = np.abs(np.diff([high_up(q) for q in (d.goal, *stops)]))
            per_mm = np.abs(np.diff([d.goal, *stops], axis=0))[:, :JAW].max(axis=1) / np.maximum(up, 1e-3)
            speeds = np.minimum(speeds, RISING * per_mm)
            slow = np.minimum(np.minimum(speeds, EASY), GENTLY * per_mm)

        def watch(q, goal):         # in the driver's thread
            nonlocal slow, slid
            if high_up(q) > start + RISEN:
                slow = speeds
            elif gently and d.met is not None and q[JAW] < d.met - self.slipped:
                slid = True
                return goal         # it slid out already, so the block is still where it was
            d.speed = slow[-len(d.route)]
            if len(d.route) == len(stops) and not gently:       # the jaw may have opened further while this was worked out:
                d.speed = max(d.speed, EASY)                    # it shouldn't creep back to where that starts
        yield from self._move(stops, EASY, watch, stop=False)
        return slid

    def _home(self):
        self.doing = "Going back"
        self.reach.place_thing((5000, 5000), 0)
        self.sag = np.zeros(3)
        yield from self._drop_it()
        yield from self._travel(self.home)

    def _drop_it(self):
        """If it's still holding something: open right there, gently, before leaving."""
        if self.driver.met is not None or HELD[0] < self.driver.goal[JAW] < HELD[1]:      # after a stop it only says where the jaw is
            self.driver.grip(None, OPENS)
            q = self.driver.goal.copy()
            q[JAW] = OPEN
            yield from self._move([q], OPENING / 2)

    # ------------------------------------------------------------------ the job

    def _ways(self, at, along, room):
        """Ways to grab a cube there: which way the jaw opens, least wrist roll first."""
        ways = []
        for k in range(4):
            opens, why = along + k * np.pi / 2, None
            xy = self._beside(at, opens, room)
            try:
                q = [self._pose(xy, h, opens, OPEN) for h in (LOWER, HOVER)][1]
                ways.append((abs(q[ROLL]), opens))
            except CantReach as e:
                why = e
        if not ways:
            raise why or CantReach("Can't reach the cube there.")
        return [o for _, o in sorted(ways)]

    @staticmethod
    def _beside(at, opens, room=0.0):
        """Where the fingertips go so the fixed finger is `room` mm short of a cube centred at `at`."""
        return np.asarray(at) - unit(opens) * (SIDE / 2 - FACE + room)

    def _squeeze(self, at, opens, room, again=1):
        """Come down round the cube and close on it. again: how often it may try a little lower. Returns (where the fingertips went, the height there)."""
        xy = self._beside(at, opens, room)
        self.reach.place_thing(at, opens)
        yield from self._hover(xy, opens, OPEN)
        self.reach.place_thing((5000, 5000), 0)
        height, touched = yield from self._down(xy, opens, OPEN, LOW)
        if touched:
            yield from self._up(xy, opens, OPEN, height)
            raise Trouble(f"A finger touched something {height:.0f} mm up, so it went back up. If that wasn't the cube, "
                          "measure the table again before the next try.")
        self.hung = xy, self.sag + self._short(xy, height)
        met = yield from self._close(xy, opens, height)
        over = False
        while again and (met < EMPTY or HELD[0] < met < HELD[1] and not self._holding() or met > ON_TOP and not over):
            again -= 1
            if met > ON_TOP and not over:       # the cube is further over than it thought. Once: if it's no different then, it's a grip
                over = True
                self.log("the finger is on top of it, trying again further over")
                self.driver.grip(None, OPENS)
                yield from self._move([self._pose(xy, height, opens, OPEN)], OPENING)
                xy = xy + unit(opens) * OVER
                yield from self._move([self._pose(xy, height, opens, OPEN)], SLOW)
                met = yield from self._close(xy, opens, height)
                continue
            # It may have slid over the cube's top: once more, a little lower
            lower = yield from self._lower(xy, opens, height)
            if lower is None:
                break
            met, height = lower
        if met > EMPTY and not HELD[0] < met < HELD[1]:         # not sure what this is, so don't let go of it
            raise Unsure(met)
        if not self._holding():
            angle = np.degrees(self.driver.angles[JAW])
            self.driver.grip(None, OPENS)
            yield from self._move([self._pose(xy, height, opens, OPEN)], OPENING)
            yield from self._up(xy, opens, OPEN, height)
            raise Trouble(f"Missed: the jaw closed to {angle:.0f} deg without the cube. Press B, then try again.")
        return xy, height

    def _lower(self, xy, opens, height):
        """Open, and close once more a little lower. Returns (the angle the jaw met something at, the height there), or None
        if it can't go lower: then the jaw is open."""
        self.log("slid off, trying again lower")
        self.driver.grip(None, OPENS)
        yield from self._move([self._pose(xy, height, opens, OPEN)], OPENING)
        guard = self.driver.guard
        if guard and guard(self.driver.angles) < CLEAR + LOW - LOWER:       # no room left
            return None
        height -= LOW - LOWER
        yield from self._move([self._pose(xy, height, opens, OPEN)], SLOW)
        if (yield from self._settle_at(xy, height, opens, OPEN)):
            return None
        return (yield from self._close(xy, opens, height)), height

    def _close(self, xy, opens, height):
        """Close until the jaw meets something, slowly where the cube gets squeezed, then hold on with just enough.
        Returns the angle it met it at."""
        d, high_up, low = self.driver, self.reach.tip_height, None
        start = d.angles[JAW]

        def watch(q, goal):         # in the driver's thread. By the goal: the jaw trails behind it, and has slowed down by then
            d.speed = FREELY if goal[JAW] > MEETS else PUSHES if goal[JAW] > SQUEEZES else CLOSING
        d.grip(None, CLOSES)
        yield from self._no_note()
        d.go([self._pose(xy, height, opens, 0.0)], FREELY, watch)
        while True:
            yield
            if d.angles[JAW] < FROM:
                low = high_up(d.angles) if low is None else low
                if high_up(d.angles) > low + RIDES:         # closing further would squeeze the block away
                    self.log(f"the jaw is on top of it, at {np.degrees(d.angles[JAW]):.0f} deg")
                    return 0.0
            with d.lock:
                past = [(t, q[JAW]) for t, q in d.past]
            if len(past) < 4 or past[-1][0] - past[0][0] < STOPPED_FOR:
                continue
            last = [q for t, q in past if t >= past[-1][0] - STOPPED_FOR]
            if d.settled() or (np.ptp(last) < STOPPED and start - last[-1] > np.radians(3)):
                break
        met = float(d.angles[JAW])
        self.log(f"jaw stopped at {np.degrees(met):.1f} deg, told {np.degrees(d.goal[JAW]):.1f}, load {abs(d.loads[JAW]):.0f} %")
        if HELD[0] < met < HELD[1]:
            d.grip(met, HOLDING)        # it's pushing that hard already, so there's nothing to wait for
            yield
            self.log(f"holding at {np.degrees(d.angles[JAW]):.1f} deg with {abs(d.loads[JAW]):.0f} %")
        return met

    def _holding(self):
        """Is the cube still between the fingers? Without it the jaw closes further."""
        d = self.driver
        return d.met is not None and HELD[0] < d.angles[JAW] < HELD[1] and d.angles[JAW] > d.met - self.slipped

    def _against(self):
        """With the cube held: (the direction it's squeezed along, where its middle is along that)."""
        tip, opens, _ = self.reach.tip(self.driver.angles)
        return unit(opens), float(tip[:2] @ unit(opens)) + SIDE / 2 - FACE

    def _let_go(self, xy, opens, height):
        """Open the jaw, step back from the cube and go up. Returns what _against does, for where it's left."""
        while not self.driver.settled():
            yield
        way, held = self._against()
        self.driver.grip(None, OPENS)
        yield from self._move([self._pose(xy, height, opens, OPEN)], OPENING / 2)
        # Without the squeeze the arm springs a little. The fixed finger can push the cube along, never pull it
        left = max(held, float(self._against()[1]))
        clear = np.asarray(xy) - unit(opens) * BACK_OFF
        # Nothing holds the arm up any more either, so it sinks a little: rise while stepping back
        yield from self._move([self._pose(clear, height + 2, opens, OPEN)], SLOW)
        yield from self._up(clear, opens, OPEN, height + 2)
        return way, left

    def _carry(self, xy, opens, height, there, turn):
        """Up and to just above its place in one go. Returns how high it is there."""
        again, sag = 1, self.sag
        while True:
            rise = self._rise(xy, height, HOVER, opens, self.driver.met)
            self.sag, self.guessed = self._guess(there), True
            goal, high = self._pose(there, HOVER, turn, self.driver.met), NEAR
            down = self._lowering(there, turn, self.driver.met)
            self.reach.hold("cube")
            try:
                stops, speeds = self._sweep([self.driver.goal, *rise], goal, True)
                way = [*stops, *down], np.append(speeds, np.full(len(down), CRUISE / 2))
            except CantReach:
                way, high = (rise, np.full(len(rise), LIFTING)), HOVER
            finally:
                self.reach.hold(None)
            slid = yield from self._along(*way, gently=True)
            has = yield from self._has_it()
            if has and not slid:
                break
            self.sag = sag
            if has:
                continue                # it only settled in the jaw: up again from down here
            if not (slid and again and (yield from self._regrip(xy, opens, height))):
                raise Trouble(f"Dropped it on the way{' up' if slid else ''}. Press B, then try again.")
            again, height = again - 1, height - (LOW - LOWER)
        if high == HOVER:               # no clear way in one go: from up there, or by the way that folds up high
            yield from self._hover(there, turn, self.driver.met)
            if not (yield from self._has_it()):
                raise Trouble("Dropped it on the way. Press B, then try again.")
        return high

    def _leave(self, at, xy, opens, height):
        """Open the jaw just far enough, step back from the cube, then up and home in one go while it opens further."""
        while not self._calm(3):
            yield
        d, free = self.driver, min(self.driver.met + FREE, WIDE - np.radians(5))
        d.grip(None, OPENS)
        yield from self._no_note()
        d.go([self._pose(xy, height, opens, jaw) for jaw in (free, WIDE)], OPENING / 2)
        while d.note or d.angles[JAW] < free:
            yield
        clear = np.asarray(xy) - unit(opens) * BACK_OFF         # a finger that touches it would drag it up
        back = self._pose(clear, height + 2, opens, WIDE)       # nothing holds the arm up any more, so it sinks a little
        self.reach.place_thing(at, opens)
        try:
            stops, speeds = self._sweep([back, *self._rise(clear, height + 2, HOVER, opens, WIDE)], self.home, True, empty=True)
        except CantReach:
            yield from self._move([back], OPENING, stop=False)
            yield from self._up(clear, opens, WIDE, height + 2)
            yield from self._home()
            return
        finally:
            self.reach.place_thing((5000, 5000), 0)
        self.doing = "Going back"
        yield from self._along([back, *stops], np.append(OPENING, speeds))

    def _rounds(self, cube, times, measure=True):
        at, along, room = cube.centre + self.aim.miss(cube.centre), cube.along, ROOM
        for n in range(times):
            target = None if measure else self.target
            spot = self._next_spot(at) if target is None else target + self.aim.miss(target)
            self.doing = f"Grabbing the cube ({n + 1} of {times})" if times > 1 else "Grabbing the cube"
            opens = self._ways(at, along, room)[0]
            self.sag, self.guessed = self._guess(self._beside(at, opens, room)), self.hung is not None
            xy, height = yield from self._squeeze(at, opens, room)

            self.doing = "Carrying it"
            turn = self._ways(spot, np.arctan2(spot[1], spot[0]), 0.0)[0]
            there = self._beside(spot, turn)
            high = yield from self._carry(xy, opens, height, there, turn)
            opens = turn
            self.doing = "Setting it down"
            down, touched = yield from self._down(there, opens, self.driver.met, height, settle=False, high=high)
            if touched:                         # stop pressing, or it springs when it lets go and drags the cube
                down += 2.0
                yield from self._move([self._pose(there, down, opens, self.driver.met)], SLOW, stop=False)
            if not measure:
                self.recent.clear()
                self.cube, clear = None, None
                around = [(*(spot + SIDE * np.array(c)), z) for c in ((-1, -1), (-1, 1), (1, -1), (1, 1)) for z in (0, SIDE)]
                for _ in self._leave(spot, there, opens, down):         # it looks as soon as the arm is out of the way
                    if target is not None and self.doing == "Going back":
                        if self.lowest.hides(self.driver.angles, self.camera, around):
                            clear = None
                        else:
                            clear = self.now if clear is None else clear
                            if self.now - clear > OUT_FOR:
                                self.doing = LOOKING
                    yield
                self.done += 1
                self.note = f"{self.done} placed."
                if target is not None:
                    self.target = None
                    self.doing, since = LOOKING, self.now
                    while self.cube is None and self.now - since < 5:
                        yield
                    self.note = f"{self.done} placed, but the camera can't see it." if self.cube is None else \
                        f"{self.done} placed, {np.hypot(*(self.cube.centre - target)):.0f} mm from where you clicked."
                while not self.driver.settled():
                    yield
                return

            way1, along1 = yield from self._let_go(there, opens, down)
            self.guessed = False                # to measure, it has to be right over it
            self.doing = "Squeezing it square, to measure where it is"
            turned = next((o for o in self._ways(spot, opens, ROOM_KNOWN)
                           if abs(np.cos(o - opens)) < 0.5), None)
            if turned is None:
                raise Trouble("Can't turn the gripper there to measure it. Press B, then try again.")
            xy, height = yield from self._squeeze(spot, turned, ROOM_KNOWN)
            way2, along2 = yield from self._let_go(xy, turned, height)
            really = np.linalg.solve(np.array([way1, way2]), [along1, along2])

            yield from self._home()
            self.doing = LOOKING
            self.recent.clear()
            self.cube, since = None, self.now
            while self.cube is None:
                if self.now - since > 10:
                    raise Trouble("Set it down, but the camera can't see it. Press B, and check the picture.")
                yield
            seen = self.cube.centre
            if np.hypot(*(seen - really)) > FAR_OFF:
                raise Trouble(f"The camera sees it {np.hypot(*(seen - really)):.0f} mm from where the arm put it. "
                              "Did something move? Not saved.")
            off = self.aim.add(seen, really, opens_deg=round(float(np.degrees(opens)), 1),
                               table_mm=round(self.table(spot), 1), set_down_mm=round(float(down), 1))
            self.done += 1
            miss = really - seen
            self.note = (f"{self.done} placed. The camera was {np.hypot(*miss):.0f} mm off there; "
                         f"with what it knew, the arm would have been {off:.0f} mm off.")
            at, along, room = really, float(np.arctan2(way2[1], way2[0])), ROOM_KNOWN

    def _next_spot(self, at):
        """The spot with the fewest tries round it, that isn't where the cube is now and can be reached."""
        def tried(s):
            return sum(np.hypot(*(np.array(t["arm_mm"]) - s)) < 15 for t in self.aim.tries)

        for spot in sorted((np.array(s) for s in SPOTS), key=tried):
            if np.hypot(*(spot - at)) < 40:
                continue
            try:
                first = self._ways(spot, np.arctan2(spot[1], spot[0]), 0.0)[0]
                if any(abs(np.cos(o - first)) < 0.5 for o in self._ways(spot, first, ROOM_KNOWN)):
                    return spot
            except CantReach:
                continue
        raise Trouble("No free spot to set it down on. Move the cube to the middle.")

    def _has_it(self):
        """As _holding, but if the jaw has closed a lot further, it finds out whether the block slipped out or only settled."""
        d = self.driver
        if self._holding() or d.met is None or d.angles[JAW] < EMPTY:
            return self._holding()
        at = float(d.angles[JAW])
        d.grip(at, HOLDING)
        while not d.past or d.past[-1][0] - d.past[0][0] < PUSH_ON:
            yield
        has = d.angles[JAW] > at - STAYS
        self.log(f"the jaw went on to {np.degrees(at):.0f} deg, and with a push to {np.degrees(d.angles[JAW]):.0f}: {'settled' if has else 'gone'}")
        return has

    def _regrip(self, xy, opens, height):
        """It slid off just above the table: take the block again, a little lower. Returns whether it has it."""
        lower = yield from self._lower(xy, opens, height)
        return lower is not None and self._holding()


class Stepper(threading.Thread):
    """Takes the job a step further 50 times a second, also during the 0.1 s of work on each picture: the arm stands still
    until its next move is told. Anything else that uses `pick` holds `lock` meanwhile."""

    def __init__(self, pick):
        super().__init__(daemon=True)
        self.pick, self.lock, self.running, self.error = pick, threading.RLock(), True, None

    def run(self):
        while self.running:
            time.sleep(TICK)
            with self.lock:
                try:
                    self.pick.tick()
                except Exception as e:          # loop() raises it again, which ends the program
                    self.error = e
                    self.pick.driver.stop()
                    return


def draw_target(out, target, table, scale):
    """Where the cube will go: its base, on the table."""
    base = placed(SHAPES["cube"][0], target, np.arctan2(target[1], target[0]))
    px = (table.pixel(np.vstack([base, target])) * scale).round().astype(int)
    cv2.polylines(out, [px[:4]], True, (0, 0, 0), 5, cv2.LINE_AA)
    cv2.polylines(out, [px[:4]], True, YELLOW, 3, cv2.LINE_AA)
    cv2.drawMarker(out, px[4].tolist(), YELLOW, cv2.MARKER_CROSS, 12, 2, cv2.LINE_AA)


class Recorder:
    """Keeps what the camera saw during each grab, and what the joints said, in cv/grabs, to see what went wrong."""

    def __init__(self, folder=HERE / "grabs"):
        self.folder, self.file, self.until, self.last = Path(folder), None, 0.0, 0.0

    def __call__(self, now, picture, pick, table):
        if pick.state == "working":
            if self.file is None:
                here = self.folder / datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
                here.mkdir(parents=True, exist_ok=True)
                (self.folder / ".gitignore").write_text("*\n")
                self.file, self.here, self.number = open(here / "joints.jsonl", "w"), here, 0
                c = pick.cube
                self.note(start=dict(cube_mm=c and c.centre.tolist(), along=c and float(c.along),
                                     correction_mm=c and pick.aim.miss(c.centre).tolist(),
                                     camera_mm=pick.camera is not None and np.asarray(pick.camera).tolist(),
                                     to_pixel=table is not None and table.to_pixel.tolist()))
            self.until = now + 2                # and a little after it stops
        elif self.file and now > self.until:
            self.close()
        if self.file and picture is not None and now - self.last > 0.09:
            self.last, self.number = now, self.number + 1
            cv2.imwrite(str(self.here / f"{self.number:05d}.jpg"), picture, [cv2.IMWRITE_JPEG_QUALITY, 85])
            d = pick.driver
            self.note(picture=self.number, t=round(now, 3), doing=pick.doing, angles=d.angles.tolist(),
                      goal=d.goal.tolist(), loads=np.asarray(d.loads).tolist())

    def note(self, **what):
        self.file.write(json.dumps(what) + "\n")

    def close(self):
        if self.file:
            self.file.close()
            print(f"recorded {self.number} pictures in {self.here}", flush=True)
            self.file = None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter (found automatically if left out)")
    args = ap.parse_args()
    from real_arm import RealArm

    class GentleArm(RealArm):
        speed = FASTEST

        def limit_jaw(self, percent):
            self.bus.write2(self.ids[JAW], TORQUE_LIMIT, int(percent * 10))

    finder = MarkerFinder()
    with PhoneCamera(port=PORT) as cam:
        try:
            arm = GentleArm(args.port)
            arm.configure()
            arm.limit_jaw(OPENS)
            if not ask_rest(arm):
                arm.close()
                return
            driver = Driver(arm)
        except BusError as e:
            sys.exit(f"ERROR: {e}")
        try:
            table = measured()
            print(f"Table: measured {time.strftime('%d %b, %H:%M', time.localtime(TABLE.stat().st_mtime))}", flush=True)
        except NotMeasured as e:
            table = str(e)
        pick = Pick(driver, Reach(arm.low, arm.high, thing="cube", box=CUBE_BOX), Aim(by_eye=HERE / "aim.json", short=SHORT), table,
                    rest=REST)
        if callable(table):
            pick.note = (f"Table measured {time.strftime('%d %b %H:%M', time.localtime(TABLE.stat().st_mtime))}. "
                         "Changed anything on the arm since? Measure it again first.")
        else:
            pick.note = table
        pick.log = lambda text: print("      " + text, flush=True)
        stepper = Stepper(pick)
        driver.start()
        stepper.start()
        print(f"On the phone, open {cam.url}", flush=True)
        try:
            loop(cam, finder, driver, pick, stepper)
        finally:
            stepper.running = driver.running = False
            stepper.join(1)
            driver.join(1)
            try:
                if driver.torque:
                    driver.stop()
                    print("Quit. The arm is still holding. To let it go limp: hold it, run this again and press T.")
                arm.close()
            except BusError:
                pass
    cv2.destroyAllWindows()


def loop(cam, finder, driver, pick, stepper):
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    cv2.imshow(WINDOW, waiting(cam))
    room, number, picture, found, table, told = screen_room(), 0, None, {}, None, None
    record, clicks = Recorder(), []
    cv2.setMouseCallback(WINDOW, lambda event, x, y, *_: event == cv2.EVENT_LBUTTONDOWN and clicks.append((x, y)))
    while True:
        if stepper.error:
            raise stepper.error
        with stepper.lock:              # a picture from before it starts looking doesn't count
            busy = pick.state == "working" and not pick.doing.startswith("Looking")
        new, number = cam.read(number)
        now = time.monotonic()
        if new is not None:
            picture, found = new, finder.detect(new)
            seen = finder.fit(found)
            table = seen or table
            cam.status, good = summary(finder, found, seen)
            good = seen is not None and (good or len(found) == 3)       # one marker hidden is fine
            cube = the_cube(find_blocks(new, seen)) if seen and not busy else None
            with stepper.lock:
                pick.now = now
                if not busy:
                    pick.see(now, cube, camera_position(seen, new.shape) if seen else None, good)
        else:
            pick.now = now
        record(now, new, pick, table)
        if picture is not None:
            shown = draw(picture, finder, found, table, None, room, None if busy else pick.cube, "cube", draw_cube)
            scale = shown.shape[1] / picture.shape[1]
            with stepper.lock:
                if clicks and table is not None:
                    pick.put_at(table.mm([np.array(clicks[-1]) / scale])[0])
                if pick.target is not None and table is not None:
                    draw_target(shown, pick.target, table, scale)
                rows = [pick.headline(), (pick.note, WHITE)]
            if cam.age() > 2:
                rows.append(("No picture from the phone: keep the page open", RED))
            lines(shown, rows)
            cv2.imshow(WINDOW, shown)
        clicks.clear()
        with stepper.lock:
            now_told = pick.state, pick.doing, pick.note
            if now_told != told:
                told = now_told
                print(f"{pick.state}: {pick.doing or pick.headline()[0]} | {pick.note}", flush=True)
        code = cv2.waitKeyEx(15)
        if code == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            record.close()
            return
        if code == 32:
            driver.stop()               # at once, even while the job is working something out
            with stepper.lock:
                pick.stop()
        elif 0 < code < 256:
            act = {"t": pick.motors, "g": lambda: pick.start(measure=False), "a": lambda: pick.start(len(SPOTS)),
                   "b": pick.go_back, "r": pick.choose_rest}.get(chr(code).lower())
            if act:
                with stepper.lock:
                    act()


if __name__ == "__main__":
    main()
