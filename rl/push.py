"""Push a block across the table to where you click, with the closed gripper: by the trained player, or by a simple rule.

    control\\run.bat ..\\rl\\push.py --port COM3                   # with rl/player.npz
    control\\run.bat ..\\rl\\push.py --port COM3 --rule            # with the hand-written rule, to compare

Close the other camera and drive windows first. It asks where the arm should rest first. Nothing moves until you
press a key:

    T        motors on / off. Off makes the arm go limp: HOLD IT FIRST
    click    first a block (a cube or a lying bar), then the spot it should go to. Nothing moves yet
    G        push it there
    Space    STOP: hold exactly where it is
    B        after a stop: go back to where it rests
    X        choose the box again, at any time: click its 4 top corners. X twice: there's no box
    L        the box has an open lid that stands up: click the middle of its far edge. L twice: it has none
    Backspace  take back the last corner, or with none left keep the old box
    R        choose where it rests: hold the arm, R twice, put it there by hand, R once more
    Esc      quit. The arm keeps holding; press T before quitting to let it go limp

The block and the spot have to be inside the white outline, with nothing else close to the way there. The arm comes down beside
the block, on the far side from the spot, and pushes until the block has been within 10 mm of the spot for half a second. After 25 s
it gives up. If it can't see the block for 1.5 s, it goes up, looks again, and carries on, at most three times. At the end it goes
back, looks, and says how far off the block is. Everything is kept in rl/pushes, to compare with the simulation.
"""

import argparse
import sys
import threading
import time
import traceback
from collections import deque
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "cv"), str(HERE.parent / "control")]
from aim_test import LOST, TOO_LOW, lines  # noqa: E402
from ask_rest import ask_rest  # noqa: E402
from bus import BusError  # noqa: E402
from find_blocks import COLOURS, SHAPES, find_blocks, silhouette  # noqa: E402
from find_markers import MarkerFinder  # noqa: E402
from find_object import camera_position, lifted  # noqa: E402
from joints import TORQUE_LIMIT  # noqa: E402
from phone_camera import PORT, PhoneCamera  # noqa: E402
from pick import CRUISE, FASTEST, HOVER, OPENS, RISE, SHORT, STEP, TICK, Aim, Pick, Recorder, Stepper, Trouble, draw_target  # noqa: E402
from player import Player  # noqa: E402
from reach import CUBE_BOX, JAW, PAN, ROLL, CantReach, Reach  # noqa: E402
from rest import REST  # noqa: E402
from see_block import FAR, Follower  # noqa: E402
from see_markers import GREEN, RED, WHITE, YELLOW, draw, screen_room, summary, waiting, write  # noqa: E402
from slide import AROUND, EVERY, GAME, HEIGHT, REACH, WAYS, Slide, SlideDriver, inside  # noqa: E402
from sort_blocks import BLUE, GONE, ON_IT, PANEL, Sort  # noqa: E402
from table import TABLE, NotMeasured, measured  # noqa: E402
from tray import BOX, WALL  # noqa: E402

SPOTS, TO, SPEED, HALF, THERE = (GAME[k] for k in ("SPOTS", "TO", "SPEED", "HALF", "THERE"))    # m, rad, m/s, m, m: from push_env.py
WINDOW = "Talos: push a block"
KEYS = ("click = a block, then the spot", "G = push it there", "Space = STOP    B = go back", "T = motors on / off (hold it)",
        "X = choose the box again    L = its open lid", "R = where it rests    Backspace = undo    Esc = quit")
PLAYERS = HERE / "player.npz", HERE / "player" / "player.npz"
PICTURE = 0.15                  # s: a picture is this old when it comes in. In the recordings it's 0.20 older than the joints next to
                                # it, and those were read about 0.05 after it came in (unpacking it, finding the markers, saving it)
STAYS = 0.5                     # s: the block has to be at the spot for this long
MOST = 25.0                     # s of pushing, all together
HIDDEN = 1.5                    # s without seeing the block: up, and look
LOOKS = 3                       # times it does that
BACK, BACK_SPEED = 0.016, 0.04  # m, m/s: how far, and how fast, the fingers back away from the block at the end
FARTHEST = 0.15                 # m: the player has learned with the spot at most 0.16 away. Further than this it gets places on the way
SLACK = 0.003                   # m: this far outside the game's area is fine
SPARE = 8.0                     # mm: between the block on its way and other things
AT_ONCE = 48.0                  # mm: the most it looks for the block round its last place
CLOSED = np.radians(8)          # the jaw further open than this has something in it
BLOCKS = {"cube": 1, "bar": 2}  # what it can push, and how many times as long as wide it is
GOES_ON = (TOO_LOW, "Stopped: the fingers are on top of something.", "Stopped: something is in the fingers' way.")     # it goes up and back
                                # by itself after these. After anything else it holds until B


class _WithBox(Sort):
    """So Slide can start it like a Pick, and it still knows the box."""

    def __init__(self, driver, reach, aim, table, rest):
        super().__init__(driver, reach, self.how_far_off, table, rest, self.box_file)


class Push(Slide, _WithBox):
    """The whole job, without a window, camera or arm: like Sort, with its box, but it slides.

    Places are as the camera sees them, like in the game: mm in here, m for the player. Only what goes to Slide, and comes from it, is
    in the arm's own terms: that's where Aim says the arm has to go for them."""

    def __init__(self, driver, make_reach, aim, player, table=lambda xy: 0.0, rest=None, box=BOX, clock=time.monotonic):
        """make_reach(tray): a Reach that knows the box. player: a Player or a Rule. clock: s, the same as for see_all and sighted."""
        self.how_far_off, self.box_file, self.player, self.clock_now = aim, box, player, clock
        self.goal, self.block, self.others = None, None, []     # mm where it goes; the Block it's pushing; the other ones
        self.no_box = False
        self.following = False          # whether the camera should look for the block while the arm's there
        self.pushing = False            # whether the job can deal with a stop by itself
        self.trouble = None
        self.fresh = None               # (x, y, turn in m and rad; when that was; how much of it was visible): put there by another thread
        self.block_at, self.when = np.zeros(3), 0.0
        self.history = deque(maxlen=150)        # (when, joints): 3 s
        self.decisions = deque(maxlen=2000)     # for the recording
        super().__init__(driver, make_reach, table, rest)
        self.no_box = self.tray is None

    # ------------------------------------------------------------------ the camera's places and the arm's

    def _real(self, seen):
        """Where the arm has to go for a place the camera sees, mm."""
        return np.asarray(seen, float) + self.aim.miss(seen)

    def _seen(self, real):
        """The other way round: where the camera would see it."""
        real, seen = np.asarray(real, float), np.asarray(real, float)
        for _ in range(8):
            seen = real - self.aim.miss(seen)
        return seen

    # ------------------------------------------------------------------ keys and clicks

    @property
    def clicking_box(self):
        return self.tray is None and not self.no_box

    def new_box(self):
        if self.clicking_box:
            self.no_box, self.corners, self.note = True, [], "No box, then."
            self._new_reach()
        else:
            self.no_box = False
            super().new_box()

    def undo(self):
        if self.clicking_box:
            super().undo()

    def _over_box(self, kind):
        """Nothing goes in it here, so it needn't be within reach."""

    def click(self, seen):
        """seen: where, mm on the table plane."""
        if self.state == "working" or self.camera is None:
            return
        if self.clicking_box or self.lid_next:
            super().click(seen)
            return
        if not callable(self.table):
            self.note = self.table
            return
        seen = np.asarray(seen, float)
        near = [(np.hypot(*(lifted(b.centre, b.height / 2, self.camera) - seen)), k) for k, b in enumerate(self.blocks or [])]
        if near and min(near)[0] < ON_IT:
            self.chosen, self.goal = self.blocks[min(near)[1]], None
            why = self._why_not(self.chosen)
            self.note = why or f"The {self.chosen.name}. Now click the spot it should go to."
            if why:
                self.chosen = None
        elif self.chosen is None:
            self.note = "No block there. Click a cube or a lying bar first."
        else:
            why = self._why_not(self.chosen, seen)
            self.goal, self.note = (None, why) if why else (seen, "G pushes it there. Or click another spot.")
            if self.unclear and not why:
                self.note += " There's also something I can't make out: is that clear of the way?"

    def headline(self):
        if self.driver.lost >= LOST or self.state != "ready":
            return Pick.headline(self)
        if self.clicking_box:
            return f"Click the 4 top corners of the box's opening ({len(self.corners)} of 4). No box: X again", YELLOW
        if self.lid_next:
            return "Click the middle of the lid's far edge. No lid: L again", YELLOW
        if not self.driver.torque:
            return Pick.headline(self)
        if self.blocks is None:
            return "Looking... Keep the arm and your hands out of the way", YELLOW
        if not self.blocks:
            go = "B = go to where it rests" if self.rest.away(self.driver.goal) else "Put one on the table"
            return f"No blocks. {go}", YELLOW
        if self.chosen is None:
            return "Click the block to push: a cube or a lying bar", GREEN
        if self.goal is None:
            return f"Click the spot the {self.chosen.name} should go to", GREEN
        return f"Hands clear, then G = push the {self.chosen.name} to the yellow square", GREEN

    def go(self):
        """The G key."""
        if not callable(self.table):
            self.note = self.table
        elif not self.driver.torque:
            self.note = "Turn the motors on first (T)."
        elif self.state == "stopped":
            self.note = "Press B to go back first."
        elif self.state == "working":
            pass
        elif self.clicking_box:
            self.note = "Show it the box first, or X: there's no box."
        elif self.blocks is None:
            self.note = "Can't see the table steadily yet. Keep the arm and your hands out of the way."
        elif self.chosen is None:
            self.note = "Click a block first."
        elif self.goal is None:
            self.note = "Click the spot it should go to first."
        else:
            self.lid_next = False
            self.reach.place_phone(self.camera)
            why = self._why_not(self.chosen, self.goal)
            home = self.driver.goal.copy() if self.rest.pose is None else self.rest.pose.copy()
            self._surround([])
            if why is None and "box" in self.reach.touching(home)[1]:
                why = "The box is where the arm rests. Move it, then press X."
            if why:
                self.note = why
                return
            self.home, self.cube = home, self.chosen            # cube: for the recording
            self.state, self.doing, self.note = "working", "Starting", ""
            self.decisions.clear()
            self.decisions.append(dict(push=dict(block=self.chosen.name, goal_m=(self.goal / 1000).tolist(), player=type(self.player).__name__)))
            self.job = self._push_it(self.chosen, self.goal)

    # ------------------------------------------------------------------ can it be done?

    def _surround(self, blocks, without=None):
        if self.tray is not None:
            super()._surround(blocks, without)
            return
        spots = [(b, self._real(b.centre)) for b in blocks if b is not without]
        self.reach.place_others([(b.kind, at, b.along, self._up_there(at)) for b, at in spots])

    @staticmethod
    def _outside(what, at, first=True):
        """Why this place is outside where the player has learned to push, or None. first: at the start; later it may be a bit further off."""
        (near, far), (right, left) = (SPOTS, TO) if first else (REACH, WAYS)
        r, way = np.hypot(*at) / 1000, np.arctan2(at[1], at[0])
        if r < near - SLACK or r > far + SLACK:
            return (f"{what} is too {'close to' if r < near else 'far from'} the arm: {r * 100:.1f} cm, and it has to be "
                    f"{near * 100:.1f} to {far * 100:.1f}. Stay inside the white outline.")
        if way < right - SLACK / r or way > left + SLACK / r:
            return f"{what} is too far to the {'right' if way < right else 'left'}. Stay inside the white outline."
        return None

    def _why_not(self, block, goal=None, first=True):
        """Why it can't push this block (to there), or None."""
        if block.kind not in BLOCKS:
            maybe = " If it's really a cube, turn it a little." if block.kind == "lying cylinder" else ""
            return f"That's {'an' if block.name[0] in 'aeiou' else 'a'} {block.name}. I can only push cubes and lying bars.{maybe}"
        why = self._outside(f"The {block.name}", block.centre, first)
        if why or goal is None:
            return why
        why = self._outside("That spot", goal)
        if why:
            return why
        if np.hypot(*(goal - block.centre)) < THERE * 1000:
            return f"The {block.name} is already there."
        try:
            start = self._landing(block, goal)
        except CantReach as e:
            return str(e)
        found = self._in_the_way(block, goal, start)
        return found and f"The {found} is in the way, or too close to it. Click another spot, or move it."

    @staticmethod
    def _way(block, goal):
        """Places on the way, mm, 10 mm apart. Straight, or if it's far, round the arm: straight could come too close to it."""
        far = np.hypot(*(goal - block))
        k = np.linspace(0, 1, int(far / 10) + 2)[:, None]
        if far <= FARTHEST * 1000:
            return block + (goal - block) * k
        (near, a), (far, b) = ((np.hypot(*p), np.arctan2(p[1], p[0])) for p in (block, goal))
        r, way = near + (far - near) * k, a + (b - a) * k
        return np.hstack([r * np.cos(way), r * np.sin(way)])

    def _next_place(self, block, goal):
        """Where the player should push it now, mm: the spot, or a place on the way there."""
        way = self._way(block, goal)
        return goal if np.hypot(*(goal - block)) <= FARTHEST * 1000 else way[np.hypot(*(way - block).T) <= FARTHEST * 1000][-1]

    def _landing(self, block, goal):
        """Where to come down beside the block, mm as the camera sees it: on the far side from the spot if it can, so it can push right
        away. Nothing it does there touches the block."""
        self._surround(self.blocks)
        at, to = block.centre / 1000, self._next_place(block.centre, goal) / 1000
        back, ways = np.arctan2(*(at - to)[::-1]), []
        for far in AROUND:
            for turn in np.radians(np.arange(-180, 180, 15)):
                spot = at + (far + (BLOCKS[block.kind] - 1) * 0.010) * np.array([np.cos(back + turn), np.sin(back + turn)])
                if all(np.hypot(*(inside(p) - p)) < 1e-6 for p in (spot, self._real(spot * 1000) / 1000)):
                    ways.append((abs(turn) + 5 * (far - AROUND[0]), tuple(spot * 1000)))
        for _, spot in sorted(ways):
            if self._clear(self._real(spot)):
                return np.array(spot)
        raise CantReach(f"There's no room for the fingers beside the {block.name}.")

    def _hits(self, at):
        """What the arm would touch with the fingertips there (mm, as the camera sees it), or None. After _surround."""
        real = inside(self._real(at) / 1000) * 1000
        q = self._solve(real, self._up_there(real) + HEIGHT)
        what = self.reach.touching(q)[1] if q is not None else ()
        if "box" in what:
            return "box"
        return min(self.others, key=lambda b: np.hypot(*(b.centre - at))).name if "another block" in what and self.others else None

    def _in_the_way(self, block, goal, start):
        """The name of what the block or the arm would hit on the way, or None."""
        self.others = [b for b in self.blocks or [] if b is not block]
        self._surround(self.others)
        way, half = self._way(block.centre, goal), SHAPES[block.kind][0][0]
        things = [(b.name, b.corners, SPARE) for b in self.others]
        if self.tray is not None:
            things.append(("box", self.tray.corners, SPARE + WALL))
        for name, corners, spare in things:
            outline = cv2.convexHull(corners.astype(np.float32))
            if any(-cv2.pointPolygonTest(outline, p.tolist(), True) < np.hypot(*half) + spare for p in way):
                return name

        def round_it(middle, r, a, b):
            return [middle + r * np.array([np.cos(w), np.sin(w)]) for w in np.linspace(a, b, max(2, int(abs(b - a) * r / 15) + 2))]

        ahead = way[1] - way[0]
        a, b = (np.arctan2(v[1], v[0]) for v in (start - block.centre, -ahead))
        fingers = round_it(block.centre, np.hypot(*(start - block.centre)), a, a + (b - a + np.pi) % (2 * np.pi) - np.pi)
        for p, ahead in zip(way[::2], np.diff(way, axis=0, append=[2 * way[-1] - way[-2]])[::2]):
            back = np.arctan2(-ahead[1], -ahead[0])
            fingers += round_it(p, half[0] + 14, back - 0.5, back + 0.5)
        return next((name for name in map(self._hits, fingers) if name), None)

    # ------------------------------------------------------------------ the job

    def _push_it(self, block, goal):
        self.spent, looks, before = 0.0, 0, [b for b in self.blocks if b is not block]
        while True:
            start = self._landing(block, goal)
            self.block, self.others = block, [b for b in self.blocks if b is not block]
            self.block_at, self.when, self.fresh = np.array([*block.centre / 1000, block.along]), self.clock_now(), None
            self.sag, self.floor, self.sliding, self.enough = np.zeros(3), 0.0, False, False
            self.ended, self.trouble, self.leaving, self.began = "", None, None, None
            self.pushing = self.following = True
            try:
                yield from self._slide(self._real(start))
            except Trouble as e:            # it stopped by itself, or came down on something
                self.pushing, self.ended = False, str(e).removeprefix("Stopped: ")
                self._leave_off()
                while self.driver.route:    # it may still be backing up
                    yield
                yield from self._home()
            self.pushing = self.following = False
            yield from self._look()
            now, name = self._same(block, before), block.name
            if now is None:
                self.chosen = self.goal = None
                self.note = f"The {name} is gone: I can't see it any more." + (self._because() if self.ended != HIDDEN else "")
                self._remember(None)
                return
            off = float(np.hypot(*(now.centre - goal)))
            if self.ended == HIDDEN and off > THERE * 1000 and looks < LOOKS and self.spent < MOST and not self._why_not(now, goal, False):
                looks, block = looks + 1, now
                self.log(f"lost sight of it, {off:.0f} mm from the spot. Again")
                continue
            break
        self._remember(off)
        if off <= THERE * 1000:
            self.chosen = self.goal = None
            self.note = f"Done: the {name} is {off:.0f} mm from the spot, after {self.spent:.0f} s of pushing."
        else:
            self.chosen = now
            self.note = f"Not quite: the {name} is {off:.0f} mm from the spot.{self._because()} G tries again."

    def _because(self):
        """Why it ended, as a sentence."""
        why = "I couldn't see it past the arm any more." if self.ended == HIDDEN else self.ended
        return f" {why[0].upper()}{why[1:]}" if why else ""

    def _remember(self, off, why=None):
        self.decisions.append(dict(end=dict(off_mm=off, seconds=round(self.spent, 2), why=str(why or self.ended))))

    def _same(self, block, others):
        """The block it was pushing, from what the camera sees now, or None. From some sides a cube looks like a lying cylinder."""
        like = [b for b in self.blocks if b.colour == block.colour and (b.kind == block.kind or (b.kind, block.kind) == ("lying cylinder", "cube"))
                and not any(o.name == b.name and np.hypot(*(o.centre - b.centre)) < GONE for o in others)]
        if not like:
            return None
        now = min(like, key=lambda b: np.hypot(*(b.centre - self.block_at[:2] * 1000)))
        if now.kind != block.kind:
            fixed = replace(now, kind=block.kind)
            self.blocks = [fixed if b is now else b for b in self.blocks]
            now = fixed
        return now

    def _carry_on(self, note):
        """It deals with the usual stops itself: up and back, and then it says what was wrong."""
        if note not in GOES_ON or self.state != "working" or not self.pushing:
            return False
        self.driver.note, self.trouble, self.sliding = "", note, False
        return True

    def _step(self):
        if self.trouble:
            trouble, self.trouble = Trouble(self.trouble), None
            self.job.throw(trouble)
        else:
            next(self.job)

    def stop(self, note="Stopped: holding here."):
        if self.pushing:
            self._remember(None, note)
        self.following = self.pushing = False
        super().stop(note)

    # ------------------------------------------------------------------ getting there and away

    def _hover(self, xy, opens, jaw, height=HOVER):
        yield from super()._hover(xy, opens, jaw, height)
        if self.driver.angles[JAW] > CLOSED:
            raise Trouble("The jaw doesn't close: there's something in it.")

    def _home(self):
        yield from self._straight_up()
        yield from super()._home()

    def _straight_up(self):
        """If the fingertips are low: up first, so nothing gets swept along."""
        now = self.driver.goal.copy()
        x, y, z = self._where(now)
        poses, last = [], now
        for h in np.arange(z + STEP, self._up_there((x, y)) + HOVER - 5, 5.0):
            q = self._solve((x, y), h)
            if q is None:
                break
            q[ROLL], q[JAW] = now[ROLL], now[JAW]
            if np.abs(q - last).max() > np.radians(12):         # it leans some other way there
                break
            poses.append(q)
            last = q
        if poses:
            yield from self._move(poses, min(CRUISE / 2, RISE * self._per_mm(poses)), stop=False)

    def _travel(self, goal, stop=True):
        """As Pick, but if something's in the way it tries from higher up, and then from further round."""
        try:
            yield from super()._travel(goal, stop)
            return
        except CantReach:
            yield from self._straight_up()
        now = self.driver.goal.copy()
        for turn in sorted(np.radians(np.arange(-90, 91, 10)), key=abs):
            q = now.copy()
            q[PAN] += turn
            if self.reach.low[PAN] < q[PAN] < self.reach.high[PAN] and self.reach.blocked([now, q]) is None:
                try:
                    stops = self.reach.route(q, goal)
                except CantReach:
                    continue
                yield from self._move(stops, stop=stop)
                return
        raise CantReach("Every way there would touch the box, a block or the phone. Take what's close to the arm away, then press B.")

    # ------------------------------------------------------------------ pushing

    def sighted(self, at, when, share=1.0):
        """From the camera's thread: the block was at (x, y in mm, turn in rad) then, and this much of it was visible."""
        self.fresh = np.array([at[0] / 1000, at[1] / 1000, at[2]]), when, share

    def wanted(self, taken):
        """What to look for in a picture from then: (kind, colour, where it was last, mm how far from there at most), or None."""
        if self.state != "working" or not self.following:
            return None
        far = float(np.clip(FAR * (taken - self.when) / 0.15, FAR, AT_ONCE)) if self.sliding else FAR
        return self.block.kind, self.block.colour, self.block_at * (1000, 1000, 1), far

    def joints_at(self, when):
        """The joints then, rad."""
        past = list(self.history)
        t, q = [t for t, _ in past], np.array([q for _, q in past])
        return np.array([np.interp(when, t, joint) for joint in q.T]) if past else self.driver.angles

    def tick(self):
        self.history.append((self.clock_now(), self.driver.angles))
        super().tick()
        if self.sliding and self.following:
            self._decide()

    def _start(self, xy):
        """It's down beside the block: from here on it slides."""
        super()._start(xy)
        self._surround(self.others)
        now, fresh = self.clock_now(), self.fresh
        if fresh:
            self.block_at = fresh[0]
        self.when = self.began = self.next = now        # nothing has touched the block yet, so what was seen before still counts
        self.told, self.last, self.arrived, self.share = self._seen(self.at) / 1000, np.zeros(2), None, 1.0
        self.player.start()

    def _decide(self):
        """Ten times a second: where the fingertips go next."""
        now, fresh = self.clock_now(), self.fresh
        if fresh and fresh[1] > self.when:
            self.block_at, self.when, self.share = fresh
            if np.hypot(*(self.block_at[:2] * 1000 - self.goal)) > THERE * 1000:
                self.arrived = None
            elif self.arrived is None:
                self.arrived = self.when
        if now < self.next - TICK / 2:
            return
        self.next = max(self.next + EVERY, now + EVERY / 2)
        tip, age, seen = self._seen(self.tip() * 1000) / 1000, now - self.when, self.block_at
        goal = self._next_place(seen[:2] * 1000, self.goal) / 1000
        if self.leaving is None:
            if self.arrived is not None and self.when - self.arrived >= STAYS - 1e-6:
                self._ends("")
            elif age > HIDDEN:
                self._ends(HIDDEN, 0)
            elif self.spent + now - self.began > MOST:
                self._ends(f"The {MOST:.0f} s were over.")
        if self.leaving is None:
            action = np.asarray(self.player(tip, seen, self.told, goal, age, BLOCKS[self.block.kind]), float)
            if not np.isfinite(action).all():
                self._ends("The player said something that isn't a number.")
                action = np.zeros(2)
        else:
            away = tip - seen[:2]
            action = away / (np.hypot(*away) + 1e-9) * BACK_SPEED / SPEED
        action = np.clip(action, -1, 1)
        told = inside(self.told + action * SPEED * EVERY)
        hits = self._hits(told * 1000)
        if hits:
            if self.leaving is None:
                self._ends(f"The {hits} got in the way.", 0)
            self.leaving = 0
        else:
            self.told = self._seen(self.to(self._real(told * 1000) / 1000) * 1000) / 1000
        self.last = action
        self.decisions.append(dict(decision=dict(
            t=round(now, 3), tip=tip.round(5).tolist(), seen=np.round(seen, 5).tolist(), age=round(age, 3), share=round(float(self.share), 2),
            action=action.round(4).tolist(), told=self.told.round(5).tolist(), goal=goal.round(5).tolist(), leaving=self.leaving is not None)))
        if self.leaving is not None:
            if self.leaving <= 0:
                self._leave_off()
                self.finish()
            self.leaving -= 1

    def _ends(self, why, back=round(BACK / BACK_SPEED / EVERY)):
        """Stop pushing. back: for how many decisions it backs away before it goes up."""
        self.ended, self.leaving = why, back

    def _leave_off(self):
        """The block isn't followed any more, and the arm has to stay off where it is now."""
        if self.began is not None:
            self.spent, self.began = self.spent + self.clock_now() - self.began, None
        self.following = False
        moved = replace(self.block, centre=self.block_at[:2] * 1000, along=float(self.block_at[2]))
        self._surround([*self.others, moved])


class Eye(threading.Thread):
    """Finds the block in every new picture while the arm pushes it, so that a slow one never holds up the arm."""

    def __init__(self, cam, push, clock=time.monotonic):
        super().__init__(daemon=True)
        self.cam, self.push, self.clock, self.running = cam, push, clock, True
        self.finder, self.follower, self.table, self.number = MarkerFinder(), Follower(), None, 0
        self.took, self.none = deque(maxlen=200), 0     # s for each picture; how many didn't have the block

    def run(self):
        while self.running:
            try:
                if not self.look():
                    time.sleep(0.003)
            except Exception:               # one bad picture. Without any, the arm stops by itself
                traceback.print_exc()
                time.sleep(0.1)

    def look(self):
        """The newest picture, if there's one it hasn't had. Returns whether there was."""
        age = self.cam.age()
        if age is None or self.push.wanted(0.0) is None:
            return False
        start = self.clock()
        new, self.number = self.cam.read(self.number)
        if new is None:
            return False
        taken = start - age - PICTURE
        found = self.finder.detect(new)
        fit = self.finder.fit(found)
        if fit is not None and (summary(self.finder, found, fit)[1] or len(found) == 3) or self.table is None:
            self.table = fit                # without a good one the last one still counts: nothing moves the phone
        what = self.push.wanted(taken)
        if what is None or self.table is None:
            return True
        kind, colour, last, far = what
        seen = self.follower.follow(new, self.table, camera_position(self.table, new.shape), kind, colour, last, self.push.joints_at(taken), far)
        if seen is not None:
            self.push.sighted(seen.at, taken, seen.share)
        self.none += seen is None
        self.took.append(self.clock() - start)
        return True


class PushRecorder(Recorder):
    """Also keeps every decision: t (s), tip, seen, told and goal (m, as the camera places things), age (s), action (-1 to 1)."""

    def __init__(self, folder=HERE / "pushes"):
        super().__init__(folder)

    def __call__(self, now, picture, push, table):
        super().__call__(now, picture, push, table)
        while self.file and push.decisions:
            self.note(**push.decisions.popleft())


def beside(shown, rows):
    """The words go in a panel next to the picture."""
    panel = np.full((shown.shape[0], PANEL, 3), 45, np.uint8)
    lines(panel, rows)
    for k, text in enumerate(KEYS):
        write(panel, text, (15, panel.shape[0] - 30 * (len(KEYS) - k)), WHITE, 0.55)
    return np.hstack([shown, panel])


def draw_all(out, push, table, camera, scale):
    """Where it can push, the blocks, the one it pushes in yellow, the spot, and the box."""
    def px(points):
        return (table.pixel(np.atleast_2d(points)) * scale).round().astype(int)

    w = np.linspace(*TO, 30)
    (near, far), ring = np.array(SPOTS) * 1000, np.column_stack([np.cos(w), np.sin(w)])
    cv2.polylines(out, [px(np.vstack([near * ring, far * ring[::-1]]))], True, WHITE, 2, cv2.LINE_AA)
    if push.tray is not None:
        rim = px(push.tray.rim(camera))
        cv2.polylines(out, [rim], True, BLUE, 3, cv2.LINE_AA)
        if push.tray.lid:
            cv2.polylines(out, [px(push.tray.lid_edge(camera))], True, BLUE, 2, cv2.LINE_AA)
        write(out, "box", tuple(int(v) for v in rim.mean(axis=0) - (18, 0)), BLUE, 0.7)
    for at in px(np.array(push.corners)) if push.corners else []:
        cv2.circle(out, tuple(at.tolist()), 6, BLUE, -1, cv2.LINE_AA)
    working = push.state == "working" and push.block is not None
    for b in (push.others if working else push.blocks) or []:
        cv2.polylines(out, [px(b.outline)], True, YELLOW if b is push.chosen else WHITE, 3 if b is push.chosen else 2, cv2.LINE_AA)
        x, y = px(lifted(b.centre, b.height, camera))[0].tolist()
        write(out, b.name, (min(max(x - 45, 5), out.shape[1] - 130), y - 24), YELLOW if b is push.chosen else WHITE, 0.55)
    if working:
        x, y, turn = push.block_at
        outline = silhouette(push.block.kind, np.array([x, y]) * 1000, turn, camera).reshape(-1, 2)
        cv2.polylines(out, [px(outline)], True, YELLOW, 3, cv2.LINE_AA)
    if push.goal is not None and (working or push.chosen is not None):
        draw_target(out, push.goal, table, scale)


def load_player(path):
    """The trained player. Exits if there isn't one, or if it was trained with another game."""
    path = Path(path) if path else next((p for p in PLAYERS if p.exists()), PLAYERS[0])
    if not path.exists():
        sys.exit(f"There's no trained player at {path}. Copy player.npz there, or use --rule.")
    player = Player(path)
    want = GAME["FRAMES"] * GAME["FRAME"] + GAME["STILL"]
    if player.many != GAME["FRAMES"] or player.layers[0][0].shape[0] != want:
        sys.exit(f"{path} was trained with another version of push_env.py: train it again.")
    print(f"Player: {path}, from {time.strftime('%d %b, %H:%M', time.localtime(path.stat().st_mtime))}", flush=True)
    return player


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter (found automatically if left out)")
    ap.add_argument("--player", help="the trained player (player.npz)")
    ap.add_argument("--rule", action="store_true", help="push with the simple hand-written rule instead")
    args = ap.parse_args()
    if args.rule:
        from push_check import Rule
        player = Rule()
    else:
        player = load_player(args.player)
    from real_arm import RealArm
    sys.setswitchinterval(0.001)        # s: the driver's thread waits this long at most for the others, not 5 ms each time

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
            driver = SlideDriver(arm)
        except BusError as e:
            sys.exit(f"ERROR: {e}")
        try:
            table = measured()
            print(f"Table: measured {time.strftime('%d %b, %H:%M', time.localtime(TABLE.stat().st_mtime))}", flush=True)
        except NotMeasured as e:
            table = str(e)

        def make_reach(tray):
            return Reach(arm.low, arm.high, thing="cube", box=CUBE_BOX, tray=tray and tray.solid, lid=tray and tray.slab)

        push = Push(driver, make_reach, Aim(by_eye=HERE.parent / "cv" / "aim.json", short=SHORT), player, table, rest=REST)
        if not callable(table):
            push.note = table
        elif push.tray is not None:
            push.note = "Is the blue outline on the box? If the box has moved: X. Open lid: L."
        push.log = lambda text: print("      " + text, flush=True)
        stepper, eye = Stepper(push), Eye(cam, push)
        for thread in driver, stepper, eye:
            thread.start()
        print(f"On the phone, open {cam.url}", flush=True)
        try:
            loop(cam, finder, driver, push, stepper)
        finally:
            eye.running = stepper.running = driver.running = False
            for thread in eye, stepper, driver:
                thread.join(1)
            try:
                if driver.torque:
                    driver.stop()
                    print("Quit. The arm is still holding. To let it go limp: hold it, run this again and press T.")
                arm.close()
            except BusError:
                pass
    cv2.destroyAllWindows()


def loop(cam, finder, driver, push, stepper):
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    cv2.imshow(WINDOW, waiting(cam))
    room, number, picture, found, table, told = screen_room(), 0, None, {}, None, None
    room = room[0] - PANEL, room[1]
    record, clicks, camera = PushRecorder(), deque(), None
    cv2.setMouseCallback(WINDOW, lambda event, x, y, *_: event == cv2.EVENT_LBUTTONDOWN and clicks.append((x, y)))
    while True:
        if stepper.error:
            raise stepper.error
        with stepper.lock:              # a picture from before it starts looking doesn't count
            busy = push.state == "working" and not push.doing.startswith("Looking")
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
                if not busy:
                    blocks = find_blocks(new, seen, COLOURS, push.tray.hides(camera) if push.tray else None, unclear)
            with stepper.lock:
                push.now = now
                if not busy:
                    push.see_all(now, blocks, camera, good, unclear)
        else:
            push.now = now
        record(now, new, push, table)
        if picture is not None:
            shown = draw(picture, finder, found, table, None, room, name=None)
            scale = shown.shape[1] / picture.shape[1]
            while clicks:
                at = np.array(clicks.popleft()) / scale
                if table is not None:
                    with stepper.lock:
                        push.click(table.mm([at])[0])
            with stepper.lock:
                if table is not None and camera is not None:
                    draw_all(shown, push, table, camera, scale)
                rows = [push.headline(), (push.note, WHITE)]
            if cam.age() > 2:
                rows.append(("No picture from the phone: keep the page open", RED))
            cv2.imshow(WINDOW, beside(shown, rows))
        clicks.clear()
        with stepper.lock:
            names = sorted(b.name for b in push.blocks) if push.blocks is not None else None
            now_told = push.state, push.doing, push.note, names
            if now_told != told:
                told = now_told
                print(f"{push.state}: {push.doing or push.headline()[0]} | {push.note} | {names}", flush=True)
        code = cv2.waitKeyEx(15)
        if code == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            record.close()
            return
        if code == 32:
            driver.stop()               # at once, even while the job is working something out
            with stepper.lock:
                push.stop()
        elif 0 < code < 256:
            act = {"t": push.motors, "g": push.go, "x": push.new_box, "l": push.lid, "\b": push.undo, "b": push.go_back,
                   "r": push.choose_rest}.get(chr(code).lower())
            if act:
                with stepper.lock:
                    act()


if __name__ == "__main__":
    main()
