# Finding things with the phone camera

An iPhone on a tripod streams to the laptop through a Safari page. Four ArUco markers taped to the
table tell the program where the camera is, so any spot in the picture becomes mm in the arm's frame:
x forward, y to the arm's left, from the pan axis.

| Run with `control\run.bat ..\cv\...` | What it does | Moves the arm? |
| --- | --- | --- |
| `see_markers.py` | Live picture with the markers, a 100 mm grid and the creeper | No |
| `pick.py --port COM3` | Grabs the green cube, sets it down on the next spot, and measures the miss | Yes, on a key |
| `sort_blocks.py --port COM3` | Tells cubes, bars and cylinders in green and orange apart, and drops the ones you want in a box | Yes, on a key |
| `aim_test.py --port COM3` | Hovers over the green cube; nudge it to exactly above, Enter saves the miss | Yes, on a key |
| `touch_markers.py` | Finds the markers by touching each with the gripper, by hand | No, motors off |
| `test_*.py` | Checks for the above. No phone or arm needed | No |

`blocks/` has the printed cube, bar and cylinder, 25 mm wide and tall. `find_blocks.py` finds them.
`placed.json` holds the misses `pick.py` measured, and it uses them for the next grabs.
`short.json` holds how far short the arm lands at each reach: 17 mm at 16 cm, 2 mm at 30 cm. And how far off to the
side, up to 4 mm, by which way it points. `learn_aim.py` works both out from the pictures of the last 30 grabs, in a few seconds and without the arm. Run it again when something on the arm has changed.

`markers.json` holds the touches and the tape-measured distances (`ruler_mm`). `aim.json` holds the
aim test's results; `aim_2026-12-24.json` has the ones from before the new gripper and the ring. `pictures/` and `.phone_cert/` stay on this laptop and aren't in git.

## What may move

- Every program that moves the arm (`pick.py`, `sort_blocks.py`, `aim_test.py`, `control/drive_real.py`) first asks whether the
  saved rest position is the one you want, and lets you pick a new one by hand (`ask_rest.py`, `rest.json`).
- Free to move: the phone and tripod (worked out again from every picture), the creeper, the arm's joints.
- Must stay: the 4 markers and the arm's base, relative to each other. A moved marker shows up as a
  warning. A moved base shows up nowhere: redo `touch_markers.py` if it shifts.

## Where this stopped, 2026-12-22

Works on the real thing: phone link, markers (match within 3 mm), finding the creeper and its neck,
hovering over it.

Aim test, first 3 tries, creeper on its back, fingertips 60 mm up:

| Creeper at (forward, left) mm | Miss | Short | Too far to the arm's left |
| --- | --- | --- | --- |
| 208, 11 | 11 mm | 7 | 7 |
| 200, -118 | 17 mm | 6 | 15 |
| 181, 121 | 7 mm | 6 | 3 |

About 6 mm short every time. The sideways part doesn't fit a plain shift or turn (8 mm left over), and
the right-hand try was hard to judge, so no correction is applied yet. The joints' own readings show
the fingertips sagging 3 to 5 mm below the goal.

## 2026-12-24: the cube

Five more tries by eye, over the cube, with the sag made up for: 0 to 18 mm off with no pattern that
predicts a new spot better than about 8 mm. Worst on the right (18 mm, and 17 mm the first time), best
straight ahead. Judging by eye is part of that, so `pick.py` lets the arm measure instead: it sets the
cube down, squeezes it from two sides so its own joints know where it is, and compares that with the camera.

## 2026-12-25: the ring, and the arm off its base and back

The arm came off the base servo, and its horn went back one tooth (14.4 deg) over: a one-off recalibration put
the pan zero right. Then the markers and the table were measured again. By ruler, 7 places: the fingertips are
where the joints say at 200 mm of reach, 5 mm higher at 160, and 14 to 19 mm lower at 280. `table.py` fits that
with sag that grows with the square of the reach, good to 2 mm where the arm grabs.

To do, in this order (2026-12-24):
- [x] Reprint the gripper body (TAL-106) on its side
- [x] Recalibrate the gripper and wrist roll
- [x] Fit the slide ring, 2.2 mm
- [ ] Tape the ring to the base; check the 4 screws in the turntable and the 4 under the base
- [x] Touch the 4 markers again (`touch_markers.py`): the new gripper moved the wrist and jaw zeros
- [x] Measure the table by ruler at 5 places (`aim_test.py --table`). It shows how much droop the ring left, and
      `pick.py` won't grab without it. Measure again after any change to the arm, the ring or the clamp
- [x] Aim test, 6 cube tries (`aim_test.py`)
- [x] `pick.py`: one grab (G) in the middle, filmed from the side. Tune the grab: height, squeeze, speed
- [x] `pick.py`: all 8 spots (A), then look at `placed.json`: are the misses steady enough to rely on?
      Yes: 8 of 8, no misses, no touching the table. The camera is 2 to 13 mm off; knowing the other spots, the arm
      aims within 1 to 8 mm of the middle, and the jaw has 12 mm of room. G no longer measures, only A does
- [x] Placing where asked: click a spot in `pick.py`, then G. On the real arm: 5 of 5, 2 to 10 mm from the click
- [x] Telling objects and colours apart, and into a box (`sort_blocks.py`). On the real arm (2026-12-26): all 6 blocks told
      apart, also a lying cylinder and a standing bar, and 6 of 6 in the box in one go, 16 to 29 cm out. The run before
      that got 5 of 6. Not tried yet: further out than 30 cm (in simulation most work, but bars and lying cylinders may have
      to be turned), and moving aside to look after a miss. Since the evening
      it comes down on a block in one move, feeling 50 times a second for anything in the way: again 6 of 6, 23 to 30 cm
      out, and coming down takes 4 s instead of 8.5. Beyond 28 cm the joints hang 4 or 10 mm low and jump between the two
      while it corrects at the bottom: the lowest finger got to 4 mm above the table there once
- [x] The faster `sort_blocks.py` (2026-12-27): it lifts, turns and goes to the box in one flowing move, opens the jaw as it
      gets there, knows the sag from the last block, and takes a block again when it slides out. No joint goes faster than
      45 deg/s and it squeezes no harder. On the real arm: 6 of 6 in one go in 67 s, looking and going back included (185 s
      before), fingers never under 9 mm by the joints. In simulation, 48 random tables of 6: 10.5 s a block instead of 18.5,
      285 of 288 in the box instead of 281. On a floppy arm with a table 5 mm higher than measured the fingers brush it there,
      2.7 N at most, more often than before: measure the table again if it does
- [x] The faster `pick.py` (2026-12-27): it lifts, goes over and comes down in one flowing move, like `sort_blocks.py`, opens the
      jaw only as far as it needs to leave, and looks where the cube ended up while it's still going back. In simulation, 36 random
      spots: 15 s a cube instead of 45 before the speed work, all 36 placed, 3 mm off on average. On the real arm, one
      run so far: 14 s, 2 mm from the click, fingers never under 9 mm by the joints
- [ ] Blocks held by their edge (2026-12-27): up close the arm landed about 10 mm shorter than it allowed for. With the wrist turned
      that's sideways, so it held lying cylinders by their edge, and 2 of them popped out next to the box, 1 of 21 that evening.
      Letting go also squeezed harder for a moment first. And once it stood still over the box for 5 s. The aim and the pause are fixed. In simulation,
      with the arm's real error: 144 of 144 in the box instead of 133, and `pick.py` puts the cube 1 mm from the click instead
      of 7. First real run (3 grabs, all in the box): 17 mm further out was right to about 3 mm up close. But the one lying cylinder was still
      held 6 mm off its middle, because the gripper stood 8 to 12 mm off to the side there, which no other grab showed. More runs with
      lying cylinders up close needed. Letting go still squeezed for 0.1 s, because the jaw's motor pushes on after it's told to
      open: now it only gets more strength once it's opening. That's only tested in simulation
- [ ] Off to the side (2026-12-27): 60 grabs over 3 evenings show the gripper up to 4 mm to its left when it points right, and the
      other way round. `learn_aim.py` learns that too now. In simulation, with that error and as much scatter as the real arm has: no
      block held more than 6 mm off its middle, 5 of 144 before, and `pick.py` 2.9 mm off instead of 3.9. It doesn't explain
      the 8 to 12 mm at that one lying cylinder. Not tried on the real arm
- [ ] The box's open lid (2026-12-27): in `sort_blocks.py`, press L and click the middle of the lid's far edge, and the arm stays
      off it. L twice: there's no lid. In simulation it touches a lid that stands up on its side of the box without this, and
      never with it. On 5 real pictures the lid it works out is where the lid is. Not tried on the real arm. A lid that
      lies flat towards the blocks makes the ones next to it unreachable: turn that away
- [x] Cube or lying cylinder (2026-12-27): from some sides they look the same. When it's that close it's now called a lying
      cylinder, because that's a safe way to grab either. A cube right below the camera may be called that on the screen
- [ ] Why does the arm land shorter up close, and 4 mm more so than on 2026-12-25? Check the 4 turntable screws, the 4 base screws and
      the clamp, then do a few grabs and run `learn_aim.py`
- [ ] The creeper. Then reinforcement learning

`drive_real.py` keeps the whole arm off the table, not just the fingers. Until the table is measured that's 21 mm up
close in, 31 at 250 mm out and 44 at 300, since the arm droops more the further it reaches.

What went wrong before:
Two videos of a grab (2026-12-24) showed that the five "Missed" grabs
   were the hardware, not the aim or the height:
   - **The fixed finger (TAL-106) swings out about 20 deg when the jaw squeezes**, so the jaw reads 1 deg with the cube
     in it. By the model the squeeze is a few percent of what the part can take, and the finger is split under the servo's screw
     (`pictures/finger_split_2026-12-24.png`): the user pulled it and the gap opens. The print file stands the part on
     end, so the layers cut across the finger. Reprint it from
     `cad/print/TAL-106_gripper-body_rev-A_on-its-side.3mf` (main folder, new, not test-printed), with supports. More
     walls alone won't help: the wall that split is 2 mm and already solid. It read 1 deg from the first grab on.
   - **The gripper touched the table when the joints said it was still about 28 mm up**, and they then "went down" 25 mm
     more without it moving. Not
     settled. All joints feel solid by hand, the servos' stored zeros match `calibration.json`, and with the motors
     off 8 of 9 table touches read within 8 mm (`check_touch.py`, `touch_check.json`; the ninth, +21, was also 35 mm
     to the side). So the joints read about right by hand.
     **Cause, found by the user (2026-12-24): the whole arm tips forward on the pan servo's shaft**, where no joint can
     feel it. `aim_test.py --height 80` over the cube, by ruler: tip 38 mm above the cube, where the joints say about
     52. That 14 mm is about 4 deg, or 2.5 mm at the turntable's edge, nearly all of the 2.8 mm gap under it. On the
     table the arm rocks back instead of pushing, so the joints feel nothing. `calcs/README.md` allows 0.1 mm of lift
     there and says to fit a slide ring otherwise.
     Fix: `cad/print/pan-slide-ring_2.2mm.3mf` (main folder; printed, fits well): a C-shaped ring that slides
     in from the front (`pictures/slide_ring.png`). A 2.6 mm one was way too thick: the
     case screws pull the servo down 0.3 mm onto its pocket floor, so the gap is 2.5 mm at most, not 2.8, and at the
     front it's nearly closed while the arm leans forward. Hold the arm upright to measure the gap or fit the ring. The opening is 32 mm
     wide, so the ring stays 3.3 mm clear of the servo cutout: the servo's ridge stands 0.7 mm above the base there.
   Both are fixed now. `pick.py` keeps the fingers at least 3 mm off the table, about 9 mm when it grabs. Every grab is
   recorded in `grabs/`.
