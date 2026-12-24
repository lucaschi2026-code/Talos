# Finding things with the phone camera

An iPhone on a tripod streams to the laptop through a Safari page. Four ArUco markers taped to the
table tell the program where the camera is, so any spot in the picture becomes mm in the arm's frame:
x forward, y to the arm's left, from the pan axis.

| Run with `control\run.bat ..\cv\...` | What it does | Moves the arm? |
| --- | --- | --- |
| `see_markers.py` | Live picture with the markers, a 100 mm grid and the creeper | No |
| `pick.py --port COM3` | Grabs the green cube, sets it down on the next spot, and measures the miss | Yes, on a key |
| `aim_test.py --port COM3` | Hovers over the green cube; nudge it to exactly above, Enter saves the miss | Yes, on a key |
| `touch_markers.py` | Finds the markers by touching each with the gripper, by hand | No, motors off |
| `test_*.py` | Checks for the above. No phone or arm needed | No |

`blocks/` has the printed cube, bar and cylinder, 25 mm wide and tall. `find_blocks.py` finds them.
`placed.json` holds the misses `pick.py` measured, and it uses them for the next grabs.

`markers.json` holds the touches and the tape-measured distances (`ruler_mm`). `aim.json` holds the
aim test's results. `pictures/` and `.phone_cert/` stay on this laptop and aren't in git.

## What may move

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

Next:
1. **Don't run `pick.py` until the arm is fixed.** Two videos of a grab (2026-12-24) showed that the five "Missed" grabs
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
     Fix: `cad/print/pan-slide-ring_2.4_2.6_2.8mm.3mf` (main folder, new, not test-printed): a C-shaped ring that
     slides in from the front (`pictures/slide_ring.png`), thickest one that still turns freely. 4 deg is a lot for a
     servo shaft, so also check the pan horn's screws and the servo's 4 case screws under the base. Then measure again.
   Then: reprint TAL-106, fit the slide ring, check the calibration, touch the markers again and redo the aim test.
   The new gripper changes the wrist and jaw zeros, so `markers.json` and `aim.json` have to be redone.
   After that G once in the middle, then A for all 8 spots. Every grab is recorded in `grabs/`.
2. Look at `placed.json`: are the misses steady enough to rely on?
3. Pick up the bar and the cylinder, orange blocks, and place where asked. Then the creeper.
