"""Tell the printed blocks apart, by shape and by colour, and drop the ones you want in a box.

    control\\run.bat ..\\cv\\sort_blocks.py --port COM3

Close the other camera and drive windows first. It asks where the arm should rest first. The first time, and
whenever the box has moved, click the 4 top corners of the box's opening in the picture. Nothing moves until
you press a key:

    T        motors on / off. Off makes the arm go limp: HOLD IT FIRST
    click    choose a block. Nothing moves yet
    G        put that one in the box
    A        all of them, one after the other
    1, 2     only the green ones, only the orange ones
    X        the box has moved: click its corners again
    Space    STOP: hold exactly where it is. The gripper stops squeezing too
    B        after a stop: go back to where it rests. It lets go of what it's holding first
    R        choose where it rests: hold the arm, R twice, put it there by hand, R once more
    Esc      quit. The arm keeps holding; press T before quitting to let it go limp

The blocks can lie anywhere on the grid that's more than 13 cm from the arm, with 3 cm or so between them for the
fingers. Far out the gripper leans outwards to reach them. It sees whether a cylinder is lying on its side and whether a
bar is standing on its end, and takes the first by its flat ends and the second near its top. With
A, 1 or 2 it goes straight from the box to the next block, by where the camera saw them at the start: don't move
them meanwhile. At the end, or when a grab goes wrong, it gets out of the way, looks again, and takes what's left. Grabbing
works as in pick.py. The block is let go just above the box, so the arm never goes into it.
"""

import argparse
import sys
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "control"))
from aim_test import AGREE, LOST, SEEN, SEEN_FOR, TOO_LOW, Driver, lines  # noqa: E402
from ask_rest import ask_rest  # noqa: E402
from bus import BusError  # noqa: E402
from find_blocks import COLOURS, HEIGHT, TALL, find_blocks  # noqa: E402
from find_markers import MarkerFinder  # noqa: E402
from find_object import camera_position, lifted  # noqa: E402
from joints import TORQUE_LIMIT  # noqa: E402
from phone_camera import PORT, PhoneCamera  # noqa: E402
from pick import (CRUISE, HOVER, LOW, LOWER, OPEN, OPENING, OPENS, ROOM, SAG_MOST, SLOW, TOUCH, Aim, Pick, Recorder,  # noqa: E402
                  Trouble)
from reach import CUBE_BOX, HELD, HELD_DOWN, JAW, ROLL, TOUCHING, UP, CantReach, Reach  # noqa: E402
from rest import REST  # noqa: E402
from see_markers import GREEN, RED, WHITE, YELLOW, draw, screen_room, summary, waiting, write  # noqa: E402
from table import TABLE, NotMeasured, measured  # noqa: E402
from touch_markers import Fingertip  # noqa: E402
from tray import BOX, NotABox, Tray  # noqa: E402

WINDOW = "Talos: sort blocks"
BLUE = (255, 160, 60)
PANEL = 470                     # px: how wide the words' part of the window is
KEYS = ("click = choose a block", "G = that one in the box", "A = all    1 = green    2 = orange", "X = the box has moved",
        "Space = STOP    B = go back", "T = motors on / off (hold it)", "R = where it rests    Esc = quit")
ON_IT = 22.0                    # mm: a click this close to a block's middle means that block
TIGHT = 7.0                     # mm: the fixed finger's room on the way down, if pick.py's ROOM doesn't fit
ABOVE_BOX = 28.0                # mm: fingertips above what the arm keeps off. A held block reaches 14 mm lower, or 18 leaning
PILE = 30.0                     # mm higher still over the box: what's in there can stick out. A cube was knocked out of the jaw
                                # by a bar that stood in the box (2026-12-26)
ON_PILE = 4.0                   # mm: held up this much while it lowers a block into the box, it's on something
CLOSED = np.radians(24)         # the jaw, about, with a block in it
MOSTLY = 0.7                    # a block must be found in this much of the last pictures
OFF_BASE = 60.0                 # mm: how far the box has to be from the middle of the arm's base, which is 45 mm round
LEAN = 58                       # deg: how far the gripper may lean outwards to reach the far corners of the grid
CLOSEST = 128.0                 # mm: closer to the arm than this it can't point down
CLEAR_BY = 9.0                  # mm: the lowest edge of the fingers above the table when it grabs. Leaning, one side of
                                # the finger is lower than the other, so it grabs that much higher
LIFT_MOST = 9.0                 # mm: ... but not more than this, or it'd miss the block
STRETCH = 230.0, 340.0          # mm of reach: between these it gets floppier. The joints settle in jumps, 6 mm at the end
LOOSE, DROOPS = 6.0, 10.0       # mm: so at the end it takes this much more for a touch, and makes up for this much
                                # more droop. A touch is gentle there: 10 mm of push is 1 or 2 N
SLID = np.radians(6)            # the jaw closing this much further than where it met a block means it's gone. A block that
                                # only settles in the jaw is 2 to 4 deg, one that slips out is 8 (2026-12-26)
BITE = 9.0                      # mm: both fingers should reach at least this far below the block's top. That counts most of
                                # all: with less, the higher one slides over the top (a far lying cylinder, in simulation)
PARALLEL, TILTED = np.radians(12), 10.0         # the fingers may be this far off parallel to the block. More counts against a grip
GUESSED = 0.06                  # further out than the table was measured: this much of the distance higher, to be safe
LAGS = 5.0                      # mm: hanging this much too low before the box
SURE_FOR = 0.6                  # s: the markers may be gone this long before it starts looking again
GONE = 15.0                     # mm: a block still this close to where it was hasn't been taken
TRIES = 2                       # times in a row it may go wrong before it stops and says so
TRIES_FAR = 4                   # ... and with a block this much of the way through STRETCH, where the arm is too floppy to
FLOPPY = 0.3                    # land right every time
MARGIN = 40.0                   # mm from a marker's middle that has to be in view: it's 25 to its edge, and the arm has cables
ROLLED = 50.0                   # mm: how far from where it was a block may be after a miss
LOOK = 6.0                      # s: how long it waits for a clear picture


class Sort(Pick):
    """As Pick, for any number of blocks and with a box to drop them in."""

    def __init__(self, driver, make_reach, aim, table=lambda xy: 0.0, rest=None, box=BOX):
        """make_reach(tray): a Reach that knows the box. box: the file the box is kept in, or None."""
        self.box, self.make_reach, self.tray = box, make_reach, Tray.load(box)
        super().__init__(driver, make_reach(self.tray), aim, table, rest)
        self.blocks = None              # what's on the table, or None while that isn't clear
        self.unclear = False            # there's also something that might be blocks touching
        self.chosen, self.corners, self.dropped = None, [], 0
        self.slipped, self.floppy, self.low = SLID, False, False
        self.lowest, self.good_at = Fingertip(), -9.0
        self.markers = list(MarkerFinder().centres.values())
        self.at_box = False             # it has just let go of a block, over the box

    # ------------------------------------------------------------------ pictures and clicks

    def see_all(self, t, blocks, camera, good, unclear=()):
        """A new picture. A block counts once it has been in the same place for a moment."""
        self.now = t
        if self.state == "working" and not self.doing.startswith("Looking"):
            return                      # the arm is in the picture: what was there before it moved still counts
        if not good:
            if t - self.good_at > SURE_FOR:         # not for one blurred picture
                self.recent.clear()
                self.blocks = None
            return
        self.good_at = t
        self.camera = camera
        self.recent.append((t, blocks, bool(unclear)))
        while self.recent[0][0] < t - 2.0:
            self.recent.popleft()
        if len(self.recent) < SEEN or t - self.recent[0][0] < SEEN_FOR:
            self.blocks = None
            return
        steady = []
        for b in blocks:
            same = sum(any(o.name == b.name and np.hypot(*(o.centre - b.centre)) < AGREE for o in others)
                       for _, others, _ in self.recent)
            if same >= MOSTLY * len(self.recent):
                steady.append(b)
        self.blocks = steady
        self.unclear = np.mean([u for _, _, u in self.recent]) >= MOSTLY
        if self.chosen is not None and self.state != "working":
            self.chosen = next((b for b in steady if b.name == self.chosen.name
                                and np.hypot(*(b.centre - self.chosen.centre)) < GONE), None)

    def click(self, seen):
        """seen: where, mm on the table plane."""
        if self.state == "working" or self.camera is None:
            return
        seen = np.asarray(seen, float)
        if self.tray is None:
            self.corners.append(seen)
            self.note = ""
            if len(self.corners) == 4:
                self._set_box()
            return
        near = [(np.hypot(*(lifted(b.centre, b.height / 2, self.camera) - seen)), k) for k, b in enumerate(self.blocks or [])]
        if near and min(near)[0] < ON_IT:
            self.chosen = self.blocks[min(near)[1]]
            self.note = f"The {self.chosen.name}. {self._why_not(self.chosen) or 'G puts it in the box.'}"
        else:
            self.chosen = None
            self.note = "That's the box. Click a block." if self.tray.inside(seen, self.camera) else "No block there."

    def _set_box(self):
        clicked, self.corners = self.corners, []
        try:
            tray = Tray.clicked(clicked, self.camera)
        except NotABox as e:
            self.note = str(e)
            return
        self.tray, self.reach = tray, self.make_reach(tray)
        self.reach.place_phone(self.camera)
        self._surround([])
        try:
            if self.rest.pose is not None and "box" in self.reach.touching(self.rest.pose)[1]:
                raise CantReach("The box is where the arm rests.")
            self._over_box("bar")
        except CantReach as e:
            self.tray, self.note = None, f"{e} Move the box, then click its 4 top corners again."
            return
        if self.box:
            tray.save(self.box)
        self.note = f"Got the box: {tray.size[0] / 10:.1f} x {tray.size[1] / 10:.1f} cm. Wrong? X = click it again."

    def new_box(self):
        if self.state == "working":
            self.note = "Press Space to stop it first."
            return
        self.tray, self.corners, self.chosen, self.note = None, [], None, ""

    def headline(self):
        if self.driver.lost >= LOST or self.state != "ready" or not self.driver.torque:
            return super().headline()
        if self.tray is None:
            return f"Click the 4 top corners of the box's opening ({len(self.corners)} of 4)", YELLOW
        if self.blocks is None:
            return "Looking... Keep the arm and your hands out of the way", YELLOW
        if not self.blocks:
            go = "B = go to where it rests" if self.rest.away(self.driver.goal) else "Put some on the table"
            return f"No blocks. {go}", YELLOW
        if self.chosen is not None:
            return f"Hands clear, then G = put the {self.chosen.name} in the box", GREEN
        return "Click a block. Or A = all, 1 = green ones, 2 = orange ones", GREEN

    # ------------------------------------------------------------------ what's where, for the arm

    def _real(self, seen):
        return np.asarray(seen) + self.aim.miss(seen)

    def _up_there(self, at):
        return max(0.0, float(self.table(at))) if callable(self.table) else 0.0

    def _surround(self, blocks, without=None):
        """Tell the arm what to stay off: the box, and these blocks."""
        around = []
        for b in blocks:
            if b is not without:
                at = self._real(b.centre)
                around.append((b.kind, at, b.along, self._up_there(at)))
        self.reach.place_others(around)
        at = self._real(self.tray.centre)
        self.reach.place("box", at, self.tray.along, self._up_there(at))

    def _why_not(self, block):
        """Why this block can't go in the box, or None."""
        try:
            self._grip(block)
            self._over_box(block.kind)
        except CantReach as e:
            return str(e)
        return None

    @staticmethod
    def _stretch(far):
        """0 for close by, up to 1 for as far out as it goes."""
        return float(np.clip((far - STRETCH[0]) / (STRETCH[1] - STRETCH[0]), 0, 1))

    def _floor(self, kind):
        """The top 25 mm of a standing bar are taken like a cube on a 25 mm step."""
        return TALL.get(kind, HEIGHT) - HEIGHT

    def _grip(self, block):
        """How to take a block: (its middle, which way the jaw opens, the fixed finger's room, the height that LOW counts
        from). Raises CantReach."""
        at = self._real(block.centre)
        far = float(np.hypot(*at))
        self._surround(self.blocks or [], without=block)
        turns = {"cube": block.along + np.arange(4) * np.pi / 2,
                 "bar": block.along + np.array([1, -1]) * np.pi / 2,            # across, never along it
                 "cylinder": np.arctan2(at[1], at[0]) + np.arange(12) * np.pi / 6,
                 "lying cylinder": block.along + np.array([0, np.pi]),          # by its flat ends: squeezed on its round
                                                                                # side it slips out (2026-12-26)
                 "standing bar": block.along + np.arange(4) * np.pi / 2}[block.kind]
        base = self._floor(block.kind) + GUESSED * max(0.0, far - getattr(self.table, "out", np.inf))
        why = None
        try:
            for room in (ROOM, TIGHT):
                ways = []
                for opens in turns:
                    xy = self._beside(at, opens, room)
                    self.floor = base
                    try:
                        q = self._pose(xy, LOW, opens, OPEN)
                        # Leaning, the moving finger can swing lower on its way shut than it was open
                        lows = [self.lowest(self._pose(xy, LOW, opens, jaw))[0][2] for jaw in np.radians([60, 45, 35, 25])]
                        lift = max(0.0, CLEAR_BY - (min(lows) - self.table(xy) - self.sag[2] - base))
                        if lift > LIFT_MOST:
                            raise CantReach
                        self.floor = base + lift
                        poses = [self._pose(xy, h, opens, OPEN) for h in (HOVER, 40, 25, LOWER)]
                        poses += [self._pose(xy, LOWER, opens, jaw) for jaw in np.radians([45, 30, 20])]
                    except CantReach:
                        why = why or CantReach(
                            f"It's too close to the arm: {far / 10:.0f} cm, and it has to be {CLOSEST / 10:.0f} or more." if far < 180
                            else f"It's too far out: {far / 10:.0f} cm." if len(turns) > 2 else
                            f"It's too far out, the way it's turned ({far / 10:.0f} cm). Turn it a quarter, or put it closer.")
                        continue
                    hits = set().union(*(self.reach.touching(q)[1] for q in poses)) & {"another block", "box"}
                    if hits:
                        why = CantReach(f"There's no room for the fingers: {' and '.join(sorted(hits))} too close.")
                        continue
                    # Leaning the way the jaw opens, the fingers aren't parallel to the block's sides any more
                    tilt = np.radians(self.reach.tip(q)[2]) * abs(np.cos(opens - np.arctan2(at[1], at[0])))
                    over = max(self.lowest.ends(self._pose(xy, LOW, opens, CLOSED))) - self.table(xy) - self.sag[2]
                    shallow = max(0.0, over - (TALL.get(block.kind, HEIGHT) - BITE))
                    ways.append((abs(poses[0][ROLL]) + (TILTED * tilt if tilt > PARALLEL else 0.0) + 5 * shallow, opens, self.floor))
                if ways:
                    _, opens, floor = min(ways)
                    return at, opens, room, floor
        finally:
            self.floor = 0.0
        raise why

    def _over_box(self, kind):
        """Where to let a block go: (its middle, which way the jaw opens, the fingertips' height). Raises CantReach."""
        nearest = self._nearest_edge()
        if nearest < OFF_BASE:
            raise CantReach(f"The box is too close to the arm: {nearest / 10:.0f} cm, and it has to be {OFF_BASE / 10:.0f} at least.")
        spots, why = self.tray.drops(), None
        first = self.dropped % len(spots)
        for spot in spots[first:] + spots[:first]:
            at, ways = self._real(spot), []
            height = self._high(kind)
            for opens in np.arctan2(at[1], at[0]) + np.arange(12) * np.pi / 6:
                xy = self._beside(at, opens)
                try:
                    shut, wide = (self._pose(xy, height, opens, jaw) for jaw in (CLOSED, OPEN))
                    self.reach.hold(kind if kind in HELD else "cube")
                    if max(self.reach.touching(q)[0] for q in (shut, wide)) > TOUCHING:
                        raise CantReach("The arm would touch the box.")
                    ways.append((abs(shut[ROLL]), opens))
                except CantReach as e:
                    why = e
                finally:
                    self.reach.hold(None)
            if ways:
                return at, min(ways)[1], height
        raise CantReach(f"Can't get over the box. {why}")

    def _high(self, kind):
        """How high the fingertips carry a block of this kind over the box, mm."""
        return self.tray.solid[2] + ABOVE_BOX + PILE + 2 * HELD_DOWN.get(kind, 0.0)

    def _nearest_edge(self):
        """mm from the middle of the arm's base to the nearest edge of the box."""
        way = np.array([np.cos(self.tray.along), np.sin(self.tray.along)])
        off = -self._real(self.tray.centre)
        out = np.abs([off @ way, off @ (-way[1], way[0])]) - self.tray.solid[:2]
        return float(np.hypot(*np.maximum(out, 0)))

    # ------------------------------------------------------------------ the job

    def go(self, colour=None, one=False):
        """one: the chosen block. Otherwise every block, of this colour if there is one."""
        wanted = None if one else [b for b in self.blocks or [] if colour in (None, b.colour)]
        if not callable(self.table):
            self.note = self.table
        elif not self.driver.torque:
            self.note = "Turn the motors on first (T)."
        elif self.state == "stopped":
            self.note = "Press B to go back first."
        elif self.state == "working":
            pass
        elif self.tray is None:
            self.note = "Show it the box first."
        elif self.blocks is None:
            self.note = "Can't see the table steadily yet. Keep the arm and your hands out of the way."
        elif one and self.chosen is None:
            self.note = "Click a block first."
        elif one and self._why_not(self.chosen):
            self.note = f"The {self.chosen.name}: {self._why_not(self.chosen)}"
        elif not one and not wanted:
            self.note = f"No {colour + ' ' if colour else ''}blocks on the table."
        else:
            self.reach.place_phone(self.camera)
            self.home = self.driver.goal.copy() if self.rest.pose is None else self.rest.pose.copy()
            self._surround([])
            if "box" in self.reach.touching(self.home)[1]:
                self.note = "The box is where the arm rests. Move it, then press X."
                return
            self.sag = np.zeros(3)
            self.cube = self.chosen if one else wanted[0]           # for the recording
            self.state, self.doing = "working", "Starting"
            self.job, self.note = self._sort(self.chosen if one else None, colour), ""

    def _sort(self, one, colour):
        """Rounds: take everything there is, straight from one to the next, and only then get out of the way and look
        whether anything's left. When something goes wrong it looks right away, as a block may have moved."""
        def wanted():
            return [one] if one is not None else [b for b in self.blocks if colour in (None, b.colour)]

        count, failed, again, took = 0, 0, 0, []
        while True:
            todo, trouble, why = wanted(), None, None
            while todo:
                block, why = self._next(todo)
                if block is None:
                    break
                try:
                    yield from self._one(block)
                except Trouble as e:
                    trouble = e
                    break
                failed = 0
                took.append(block)
                self.blocks = [b for b in self.blocks if b is not block]
                todo = [] if one is not None else wanted()
            if trouble is not None:
                failed += 1
                if failed >= (TRIES_FAR if self.floppy else 1 if one is not None else TRIES):
                    raise trouble
                self.log(str(trouble))
                while not self.driver.settled():        # it may still be backing away from the table
                    yield
                others = [b for b in self.blocks if b is not block]
                now = yield from self._look_again(block, others)
                if one is not None:
                    if now is None:
                        raise trouble
                    one = self.chosen = now
                continue
            if not took:
                if one is not None:
                    raise CantReach(f"The {one.name}: {why}")
                break
            left = self.blocks
            yield from self._home()
            yield from self._look()
            back = [b for b in self.blocks if not any(o.name == b.name and np.hypot(*(o.centre - b.centre)) < GONE for o in left)]
            still = [b for b in took if any(o.name == b.name and np.hypot(*(o.centre - b.centre)) < GONE for o in self.blocks)]
            count += max(0, len(took) - len(back))      # one may have bounced out again
            took = []
            if still:
                again += 1
                if one is not None or again >= TRIES:
                    raise Trouble(f"The {still[0].name} is still where it was. Press B, then try again.")
            if one is not None:
                self.chosen, self.note = None, f"The {one.name} is in the box."
                return
        what = f"{count} in the box" if count else "Nothing to do"
        if todo:
            what += f". Left the {todo[0].name}: {why}"
        elif self.unclear:
            what += ". Something's left that I can't make out: are two touching?"
        self.chosen, self.note = None, what if what.endswith(("?", ".")) else what + "."

    def _carry_on(self, note):
        """Far out it can sag too low all by itself. It has backed up by then, so that's just a try that went wrong."""
        if note != TOO_LOW or self.state != "working" or not self.floppy:
            return False
        self.driver.note, self.low = "", True
        return True

    def _step(self):
        if self.low:
            self.low = False
            self.job.throw(Trouble(TOO_LOW))
        else:
            next(self.job)

    def _next(self, todo):
        """The nearest block that can be taken, or None and why the first can't."""
        why = None
        for block in sorted(todo, key=lambda b: np.hypot(*b.centre)):
            no = self._why_not(block)
            if no is None:
                return block, None
            why = why or no
        return None, why

    def _look(self):
        """Wait for a clear picture from after now."""
        self.doing = "Looking at the table"
        self.recent.clear()
        self.blocks, since = None, self.now
        while self.blocks is None:
            if self.now - since > LOOK:
                raise Trouble("Can't see the table any more. Check the phone, then press B.")
            yield

    def _look_again(self, block, others):
        """After a miss: see where the block is now. The jaw knows it missed, but only the camera knows where the block went,
        and the arm is in its way. So it moves aside, just far enough. Returns the block, or None if it's gone."""
        def found():
            """It may have fallen over, so it needn't have the same name."""
            like = [b for b in self.blocks if (b.colour, b.kind.split()[-1]) == (block.colour, block.kind.split()[-1])
                    and not any(o.name == b.name and np.hypot(*(o.centre - b.centre)) < GONE for o in others)]
            return min(like, key=lambda b: np.hypot(*(b.centre - block.centre)), default=None)

        if (yield from self._aside(block, others)):
            try:
                yield from self._look()
                if found() is not None:
                    return found()
            except Trouble:
                pass
        yield from self._home()                 # can't see it from here, so all the way out of the picture
        yield from self._look()
        return found()

    def _aside(self, block, others):
        """Up, and the shortest way to where the camera can see the blocks past the arm. False if there's no such place."""
        self.doing = "Moving aside to look"
        yield from self._drop_it()
        self.reach.hold(None)
        self.at_box, self.floor, self.touch, self.sag_most = False, 0.0, TOUCH, SAG_MOST
        self._surround(others)
        tip, opens, _ = self.reach.tip(self.driver.goal)
        if tip[2] < HOVER + self.table(tip[:2]):
            try:
                yield from self._move([self._pose(tip[:2], HOVER, opens, OPEN)], CRUISE / 2)
            except CantReach:
                return False
        now = self.driver.goal.copy()

        def ring(at, r, heights=(0, HEIGHT)):
            return [(at[0] + r * np.cos(a), at[1] + r * np.sin(a), z) for a in np.arange(8) * np.pi / 4 for z in heights]

        here = self.reach.tip(now)[0][:2]       # it may have fallen right under the arm
        points = ring(block.centre, ROLLED) + ring(block.centre, 0) + ring(here, ROLLED) + ring(here, 0)
        for m in self.markers:
            points += ring(m, MARGIN, (0,))
        for b in others:
            points += ring(b.centre, 20)
        ways = []
        for folded in (0.0, 0.5, 1.0):
            for turn in np.radians(np.arange(-180, 181, 10)):
                q = now.copy()
                q[0] += turn
                for j, v in UP.items():
                    q[j] += (v - q[j]) * folded
                if self.reach.low[0] < q[0] < self.reach.high[0]:
                    ways.append((float(np.abs(q - now).max()), q))
        for _, q in sorted(ways, key=lambda w: w[0]):
            if not self.lowest.hides(q, self.camera, points) and self.reach.blocked([now, q]) is None:
                self.sag = np.zeros(3)
                yield from self._move([q])
                return True
        return False

    def _one(self, block):
        """Take a block and drop it in the box."""
        self.doing = f"Grabbing the {block.name}"
        self.sag = np.zeros(3)
        at, opens, room, floor = self._grip(block)
        far = np.hypot(*at)
        self.floppy = self._stretch(far) > FLOPPY
        self.touch, self.sag_most = TOUCH + LOOSE * self._stretch(far), SAG_MOST + DROOPS * self._stretch(far)
        self._surround(self.blocks)             # on the way there it stays off this one too
        if self.at_box:                         # stay above its rim until it's well clear of it
            self.at_box = False
            try:
                yield from self._travel(self._pose(self._beside(at, opens, room), self.tray.solid[2] + ABOVE_BOX, opens, OPEN))
            except CantReach:
                pass                            # then it folds up high first
        self.floor = floor
        xy, height = yield from self._squeeze(at, opens, room, 3 if self._stretch(far) else 1)
        self._surround(self.blocks, without=block)
        yield from self._up(xy, opens, self.driver.met, height)
        if not self._holding():
            raise Trouble(f"Dropped the {block.name} on the way up. Press B, then try again.")

        self.doing = f"Carrying the {block.name} to the box"
        self.floor, self.touch, self.sag_most = 0.0, TOUCH, SAG_MOST
        up = self._high(block.kind)
        try:                            # above the box's rim first, and only then towards it
            yield from self._move([self._pose(xy, up, opens, self.driver.met)], CRUISE / 2)
            short = self._short(xy, up)
            if short[2] > LAGS:         # far out it droops too much to clear the rim
                self.sag = self.sag + short
                yield from self._move([self._pose(xy, up, opens, self.driver.met)], CRUISE / 2)
        except CantReach:
            pass                        # then it goes by the way that folds up high
        self.sag = np.zeros(3)          # what it was down there says nothing about up here
        spot, opens, height = self._over_box(block.kind)
        there = self._beside(spot, opens)
        self.reach.hold(block.kind if block.kind in HELD else "cube")
        yield from self._travel(self._pose(there, height, opens, self.driver.met))
        try:                            # the arm sags a few mm. Far out it may have no reach left to make up for it, and
            sag, self.sag = self.sag, self.sag + self._short(there, height)     # this high above the box it needn't
            yield from self._move([self._pose(there, height, opens, self.driver.met)], SLOW)
        except CantReach:
            self.sag = sag
        if not self._holding():
            raise Trouble(f"Dropped the {block.name} on the way. Press B, then try again.")
        self.doing = f"Dropping the {block.name} in"
        height = yield from self._lower(there, opens, height)
        self.driver.grip(None, OPENS)
        yield from self._move([self._pose(there, height, opens, OPEN)], OPENING)
        self.reach.hold(None)
        self.dropped += 1
        self.at_box = True

    def _lower(self, xy, opens, height):
        """Down to just above the rim, so the block doesn't bounce out, or until it's on what's in there already. Returns the
        height it got to."""
        above = self._short(xy, height)[2]
        for h in np.arange(height - 5, height - PILE - 1, -5):
            try:
                yield from self._move([self._pose(xy, h, opens, self.driver.met)], SLOW * 2)
            except CantReach:
                break
            height = h
            if self._short(xy, h)[2] < above - ON_PILE:
                self.log("on what's in the box already")
                break
        return height

    def _home(self):
        self.reach.hold(None)
        self.at_box, self.floor, self.touch, self.sag_most = False, 0.0, TOUCH, SAG_MOST
        yield from super()._home()


def beside(shown, rows):
    """The words go in a panel next to the picture: written over it, they'd hide the box."""
    panel = np.full((shown.shape[0], PANEL, 3), 45, np.uint8)
    lines(panel, rows)
    for k, text in enumerate(KEYS):
        write(panel, text, (15, panel.shape[0] - 30 * (len(KEYS) - k)), WHITE, 0.55)
    return np.hstack([shown, panel])


def draw_all(out, pick, table, camera, scale):
    """Each block's outline and name, the chosen one in yellow, the box, and how close to the arm is too close."""
    def px(points):
        return (table.pixel(np.atleast_2d(points)) * scale).round().astype(int)

    a = np.radians(np.arange(-85, 86, 5))
    cv2.polylines(out, [px(CLOSEST * np.column_stack([np.cos(a), np.sin(a)]))], False, RED, 1, cv2.LINE_AA)
    write(out, "too close", tuple((px((CLOSEST - 75, -20))[0]).tolist()), RED, 0.5)
    if pick.tray is not None:
        rim = px(pick.tray.rim(camera))
        cv2.polylines(out, [rim], True, BLUE, 3, cv2.LINE_AA)
        write(out, "box", tuple(int(v) for v in rim.mean(axis=0) - (18, 0)), BLUE, 0.7)
    for at in px(np.array(pick.corners)) if pick.corners else []:
        cv2.circle(out, tuple(at.tolist()), 6, BLUE, -1, cv2.LINE_AA)
    for b in pick.blocks or []:
        colour = YELLOW if b is pick.chosen else WHITE
        cv2.polylines(out, [px(b.outline)], True, colour, 3 if b is pick.chosen else 2, cv2.LINE_AA)
        x, y = px(lifted(b.centre, b.height, camera))[0].tolist()
        write(out, b.name, (min(max(x - 45, 5), out.shape[1] - 130), y - 24), colour, 0.55)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter (found automatically if left out)")
    args = ap.parse_args()
    from real_arm import RealArm

    class GentleArm(RealArm):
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

        def make_reach(tray):
            return Reach(arm.low, arm.high, thing="cube", box=CUBE_BOX, tray=tray and tray.solid, lean=LEAN)

        pick = Sort(driver, make_reach, Aim(by_eye=HERE / "aim.json"), table, rest=REST)
        if not callable(table):
            pick.note = table
        elif pick.tray is not None:
            pick.note = "Is the blue outline on the box? If the box has moved: X."
        pick.log = lambda text: print("      " + text, flush=True)
        driver.start()
        print(f"On the phone, open {cam.url}", flush=True)
        try:
            loop(cam, finder, driver, pick)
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


def loop(cam, finder, driver, pick):
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    cv2.imshow(WINDOW, waiting(cam))
    room, number, picture, found, table, told, kept = screen_room(), 0, None, {}, None, None, 0.0
    room = room[0] - PANEL, room[1]
    record, clicks, camera = Recorder(), deque(), None
    cv2.setMouseCallback(WINDOW, lambda event, x, y, *_: event == cv2.EVENT_LBUTTONDOWN and clicks.append((x, y)))
    while True:
        new, number = cam.read(number)
        now = time.monotonic()
        if new is not None:
            picture, found = new, finder.detect(new)
            seen = finder.fit(found)
            table = seen or table
            cam.status, good = summary(finder, found, seen)
            good = seen is not None and (good or len(found) == 3)       # one marker hidden is fine
            blocks, unclear = [], []
            if seen is not None:
                camera = camera_position(seen, new.shape)
                if pick.state != "working" or pick.doing.startswith("Looking"):
                    skip = pick.tray.hides(camera) if pick.tray else None
                    blocks = find_blocks(new, seen, COLOURS, skip, unclear)
            pick.see_all(now, blocks, camera, good, unclear)
            if now - kept > 3 and record.folder.exists():       # the latest picture, to check the colours on
                kept = now
                cv2.imwrite(str(record.folder / "latest.png"), new)
        else:
            pick.now = now
        pick.tick()
        record(now, new, pick, table)
        if picture is not None:
            shown = draw(picture, finder, found, table, None, room, name=None)
            scale = shown.shape[1] / picture.shape[1]
            while clicks:
                at = np.array(clicks.popleft()) / scale
                if table is not None:
                    pick.click(table.mm([at])[0])
            if table is not None and camera is not None:
                draw_all(shown, pick, table, camera, scale)
            rows = [pick.headline(), (pick.note, WHITE)]
            if cam.age() > 2:
                rows.append(("No picture from the phone: keep the page open", RED))
            cv2.imshow(WINDOW, beside(shown, rows))
        clicks.clear()
        names = sorted(b.name for b in pick.blocks) if pick.blocks is not None else None
        now_told = pick.state, pick.doing, pick.note, names
        if now_told != told:
            told = now_told
            print(f"{pick.state}: {pick.doing or pick.headline()[0]} | {pick.note} | {names}", flush=True)
        code = cv2.waitKeyEx(15)
        if code == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            record.close()
            return
        if code == 32:
            pick.stop()
        elif 0 < code < 256:
            act = {"t": pick.motors, "g": lambda: pick.go(one=True), "a": pick.go, "1": lambda: pick.go("green"),
                   "2": lambda: pick.go("orange"), "x": pick.new_box, "b": pick.go_back,
                   "r": pick.choose_rest}.get(chr(code).lower())
            if act:
                act()


if __name__ == "__main__":
    main()
