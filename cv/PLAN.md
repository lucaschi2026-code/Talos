# Plan: computer vision for picking mixed shapes

The real arm can now be driven from the laptop (see [`control/NEXT_STEPS.md`](../control/NEXT_STEPS.md)). The next step is a camera, so the arm can find objects on the table and pick them up by itself. We want it to handle **mixed shapes**, not only one cube.

This plan is ordered. Each goal has a "done when" so you know when to move on.

## What the camera has to do

Most of the picking already exists. `sim/autopick.py` plans a whole pick from three facts about the block: its centre (x, y), which way it's turned (yaw), and its size. In the sim it reads these from the physics. After that the code is all written: inverse kinematics, pan and roll, approach height, grip, and the carry to the box.

So the camera's job is: **report each object's centre, angle, width and height in the arm's frame, in mm.** No machine learning is needed for this.

Mixed shapes add three things a single cube didn't need:

1. **Height.** Each object's height is needed for three reasons:
   - **Position.** The camera sees an object's top face, which looks further out than it is. With the camera 520 mm up, the top of a 30 mm object 300 mm from the point under the camera looks about 18 mm too far out. The pick plan leaves a 3 mm gap (`GAP`).
   - **Approach.** The planner comes down from a tool height of 55–80 mm with the fingers hanging 18 mm lower, so taller objects get hit on the way in.
   - **Grip height.** The planner closes with the tool point 25 mm above the table, which misses flat objects.
2. **Grip direction.** A cube has four equal faces. Other shapes have to be gripped across a direction narrow enough for the jaw.
3. **Finding objects without knowing their colour.** With a depth camera, anything that sticks up from the table is an object.

## What the gripper can hold

Mixed shapes are limited by the jaw more than the camera. The moving jaw pivots instead of sliding, so wider objects sit in a steeper wedge and squeeze out. From `sim/README.md`:

| Grip surface | Widest 200 g cube held |
| --- | --- |
| Friction 0.3 (bare PLA) | 25 mm (drops at 30 mm) |
| Friction 0.5 (grip pads or rubber) | 40 mm |

So pick test objects under about **25 mm** across their gripping direction, or about 40 mm once the jaw has grip pads, and under the **200 g** payload. Round objects that can roll, like a ball or a cylinder on its side, are a harder case to leave for later.

## The camera stays off the arm

The shoulder is already the weak joint. With the arm straight out and 200 g held, it needs 1.73 N·m, which is 59 % of stall and 1.77× the continuous limit (`calcs/matlab/design_check_results.md`). Anything on the gripper costs about as much as the same weight of payload. Depth cameras weigh 60–100 g or more, so the camera goes on a fixed stand.

## Camera options

### If "mixed shapes" means any object: a depth camera

A depth camera gives a height map of the table. Subtract a capture of the empty table, and every pixel more than about 5 mm above it belongs to an object. That gives each object's footprint, height and position in one step.

| | **1. Intel RealSense D435 (recommended)** | **2. Luxonis OAK-D Lite** |
| --- | --- | --- |
| Price | About $320–340 | $269 (went up from $169 in July 2026) |
| Range | Minimum about 0.3 m, so it works mounted about 0.5 m up | Works at that height too |
| Why | Global-shutter depth (whole frame captured at once), the usual choice for tabletop arms, mature SDK | Cheaper, does some processing on the camera |
| Against | Costs more | Smaller stereo baseline (lens spacing), so expect noisier depth at this distance (not measured yet) |
| Python on Ryan's PC | `pyrealsense2` 2.59 imports and starts | `depthai` 3.13 imports |

Ruled out:
- **Orbbec Gemini:** its Python SDK (`pyorbbecsdk`) has no Python 3.12 wheel.
- **RealSense D405:** more accurate up close, but about $420, and it's built for 7–50 cm, which is the edge of our mounting height.

### If "mixed shapes" means a fixed set we choose: a $40 webcam

If the objects are a known set (for example a cube, a cylinder and a bar), a plain camera is enough. It recognises each object from its outline and looks up the height from a table we write once.

- **Arducam 1080P low-distortion USB camera, about $40:** manual-focus M12 lens, under 1 % distortion, 83° diagonal field of view, standard USB webcam (UVC, no driver). The calibration is only valid while focus stays put, and this lens can't refocus by itself. It's a bare board, so print a bracket.
- **Logitech C920s, about $50–70**, is the alternative with a built-in mount. Autofocus has to be turned off in code (`CAP_PROP_AUTOFOCUS=0`), and it needs a checkerboard lens calibration.

**Decision for the team:** a fixed set of objects (the Arducam) or anything on the table (the D435)?

## Smart App Control

On 4 December 2026, in a scratch folder on Ryan's PC, these all imported with Python 3.12 under Smart App Control:
- `opencv-python` 5.1, including `cv2.aruco`, and it opened the laptop webcam
- `pyrealsense2` 2.59
- `depthai` 3.13

So the camera code can go in the `talos-sim` environment, like the servo code. The calibration can be prototyped on the laptop webcam before any camera arrives.

## Goals, in order

### 1. Camera mounted, and an image you can trust

- **Mount:** a rigid stand about 520 mm above the table, looking down over the workspace in front of the arm. Don't put it over the base: in the zero pose the arm reaches about 500 mm straight up. At that height an 83° lens covers the reach area (about 800 × 450 mm, from ±110° pan and 402 mm reach) at about 0.4 mm per pixel.
- **Settings:** lock focus, exposure and white balance.
- **Software:** add `opencv-python` (and the depth SDK, if we buy a depth camera) to `control/requirements.txt`.

**Done when:** the image doesn't shift or change between frames, and the camera code runs from `control\run.bat`.

### 2. Calibrate camera pixels to the arm's frame

- **Markers:** tape four ArUco markers (printed square codes OpenCV finds and measures) to the table.
- **Use the arm as the ruler:** jog the fingertip onto each marker, read the joint angles, and the sim's kinematics gives the marker's position in the arm's frame. This avoids ruler errors and any mismatch between the real arm and the sim.
- **Camera pose:** find it from the markers with `cv2.solvePnP`. Then any pixel becomes a ray, and we can intersect it with the plane at any height. That's how the height correction is done.

**Done when:** you touch a few random spots and the camera's estimate is within about 3 mm of where the arm says the tip is.

### 3. Find the objects

- **Depth camera:**
  - Subtract the empty table and keep pixels more than about 5 mm above it.
  - Split them into objects (contours).
  - For each object, find its footprint, its height (the highest points, not single noisy pixels) and its centre.
- **Plain camera:**
  - Find each object's outline, either by colour or against a capture of the empty table.
  - Recognise which known object it is and look up its height.
- **Both:** convert to the arm's frame with goal 2's calibration.

**Done when:** each object's detection holds steady within about 1 mm and 2°, and matches the arm-touch check.

### 4. Choose a grip for any shape

`autopick.py` assumes a cube: `self.half`, four grip faces, and a fixed 25 mm grip height. Change `_plan()` to take an object's centre, grip direction, width across that direction, and height. Then set:
- the approach height to clear the object's top
- the grip height for short objects
- the jaw opening from the width

The rule for **which direction to grip** is a real design choice: the narrowest width, the direction that needs the least wrist roll, or one that grips nearer the centre of mass.

Test it in the sim first. Add cylinders and boxes of different sizes to `test_autopick.py`, as was done for cubes. This can start before any camera arrives.

**Done when:** `test_autopick.py` passes the new shapes in the sim.

### 5. Close the loop on the real arm

- Put the detected objects into the sim twin, so you can check them in the viewer before the arm moves.
- Pass them to the planner, and run the auto pick on the real arm.

**Before this:** the auto pick has to work for a hand-placed cube. It passes 23 of 42 sim cases until the gripper question is settled (change the CAD, or remount the gripper). Otherwise gripper misses get blamed on the camera.

**Done when:** the arm picks objects of each test shape put anywhere in reach and drops them in the box.

## Where the code goes

```
cv/
  PLAN.md          this file
  camera.py        open the camera, lock settings, grab frames (and depth)
  calibrate_cam.py goal 2: markers, arm-touch points, camera pose
  calibration.json saved by calibrate_cam.py, committed
  detect.py        goal 3: objects in the arm's frame
```

## Sources

- Gripper widths: `sim/README.md` and `sim/check_results.md`. Shoulder torque: `calcs/matlab/design_check_results.md`.
- SO-101 camera layouts (overhead plus wrist): [Seeed: building the workspace](https://wiki.seeedstudio.com/robotics/soarm_sim2real_vla_chapter_8/), [Seeed: camera configuration](https://wiki.seeedstudio.com/robotics/soarm_physical_ai_course_chapter_12/), [LeRobot real-world robot](https://huggingface.co/docs/lerobot/en/getting_started_real_world_robot)
- Pixel to table with markers: [robotexchange: ChArUco and pixel-to-world](https://www.robotexchange.io/t/how-to-do-calibration-using-charuco-and-pixel-to-world/4193), [OpenCV forum: 2D pixels to 3D points](https://forum.opencv.org/t/converting-2d-pixel-points-to-3d-world-points/18595), [arXiv 1910.14109](https://arxiv.org/pdf/1910.14109), [arXiv 2608.15968: low-cost arm colour sorting](https://arxiv.org/pdf/2608.15968)
- Depth cameras: [OpenCV: Orbbec vs RealSense](https://opencv.org/a-quick-comparison-of-the-orbbec-and-realsense-3d-cameras/), [D435 at CDW](https://cdw.com/product/intel-realsense-d435-depth-camera/5206596), [D435 at Staples](https://www.staples.com/intel-realsense-d435-2mp-depth-camera-82635awgdvkprq/product_IM12GW462), [D435if range at RS Online](https://ie.rs-online.com/web/p/depth-cameras/0155773), [OAK-D Lite](https://shop.luxonis.com/products/oak-d-lite-1), [OAK-D Lite price change](https://shop.luxonis.com/pages/pricing-change-oak-lite-oak-1), [D405 datasheet (Seeed)](https://files.seeedstudio.com/Bazaar/product_pdf/100000540.pdf)
- Webcams: [Arducam 1080P low-distortion](https://www.arducam.com/product/arducam-1080p-low-light-low-distortion-usb-camera-module-with-microphone/), [Logitech C920s](https://www.logitech.com/en-us/shop/p/c920s-pro-hd-webcam.960-001257)
