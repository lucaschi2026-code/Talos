# Finding things with the phone camera

An iPhone on a tripod streams to the laptop through a Safari page. Four ArUco markers taped to the
table tell the program where the camera is, so any spot in the picture becomes mm in the arm's frame:
x forward, y to the arm's left, from the pan axis.

| Run with `control\run.bat ..\cv\...` | What it does | Moves the arm? |
| --- | --- | --- |
| `see_markers.py` | Live picture with the markers, a 100 mm grid and the creeper | No |
| `aim_test.py --port COM3` | Hovers over the creeper; nudge it to exactly above, Enter saves the miss | Yes, on a key |
| `touch_markers.py` | Finds the markers by touching each with the gripper, by hand | No, motors off |
| `test_*.py` | Checks for the above. No phone or arm needed | No |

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

Next:
1. A better aim test: click an X drawn on paper, hover about 10 mm above it, nudge, at 5 or 6 spots.
   Make up for the sag from the joint readings. The table reads -13 to +7 mm high at the markers, so
   come down slowly.
2. Work out the correction from that and use it.
3. Grab the creeper by the neck: 21 to 27 mm wide but only about 20 mm long, and the fingers are 20 mm
   wide. Then place it.
