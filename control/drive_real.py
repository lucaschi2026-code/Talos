"""Phase 5: drive the real arm from the keyboard, with the sim's window showing the real arm live.

    control\\run.bat drive_real.py              # finds the adapter by itself
    control\\run.bat drive_real.py --port COM3

The driving keys are the sim's (KEYMAP in sim/drive.py): hold a key and the joint moves at the
sim's jog speed. Every step is checked in the sim first: a move that would push the arm further
into the table or into itself isn't sent.

    Space   stop: hold exactly where it is
    R       back to the ready pose, at jog speed
    T       torque on / off. Off makes the arm go limp: SUPPORT IT FIRST
    Esc     quit. The arm keeps holding; run this again, or press T before quitting to let it go limp

If the arm stops answering (most often the 12 V plug), the window says so and nothing is sent.
"""

import argparse
import sys
from pathlib import Path

import glfw
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "sim"))
from drive import JOG_SPEED, JOINTS, KEYMAP, key_label  # noqa: E402  (the sim's keys and speed)

from bus import BusError  # noqa: E402
from joints import NAMES, SIM_MODEL  # noqa: E402
from real_arm import TORQUE_PCT, RealArm  # noqa: E402

assert JOINTS == NAMES, "sim/drive.py and control/joints.py list the joints differently"
LEAD = np.radians(10)        # a target may run this far ahead of its joint (the jaw's squeeze)
CONTINUOUS = 100 / 3         # % of max: the calcs' rule of thumb for sustained load


class PoseCheck:
    """How far a pose pushes the arm into the table or itself, from the sim's collision shapes."""

    def __init__(self, m):
        self.m, self.d = m, mujoco.MjData(m)

    def depth(self, q):
        self.d.qpos[:6] = q
        mujoco.mj_forward(self.m, self.d)
        return sum(max(0.0, -c.dist) for c in self.d.contact[:self.d.ncon])

    def allowed(self, now, target):
        """A target is fine if it doesn't push in any deeper than the arm is now (so it can always back out)."""
        return self.depth(target) <= self.depth(now) + 1e-5


def step_targets(targets, angles, pressed, homing, ready, frame, arm, check):
    """New targets from the keys held (or from homing), clamped and checked. Returns (targets, note)."""
    rate = np.array([pressed.get(j, 0) for j in JOINTS], float) * JOG_SPEED * frame
    if homing:
        rate = np.clip(ready - targets, -JOG_SPEED * frame, JOG_SPEED * frame)
    if not rate.any():
        return targets, ""
    want = np.clip(targets + rate, arm.low, arm.high)
    want = np.clip(want, angles - LEAD, angles + LEAD)
    if check.allowed(angles, want):
        return want, ""
    # Something would hit: take each joint's move on its own, and keep the ones that are fine.
    out, blocked = targets.copy(), []
    for i in np.flatnonzero(want != targets):
        trial = out.copy()
        trial[i] = want[i]
        if check.allowed(angles, trial):
            out = trial
        else:
            blocked.append(JOINTS[i])
    return out, f"Not sent: {', '.join(blocked)} would push into the table or the arm."


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM port of the adapter (found automatically if left out)")
    args = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(str(SIM_MODEL))
    d = mujoco.MjData(m)
    ready = m.key("ready").qpos[:6].copy()
    check = PoseCheck(m)

    try:
        arm = RealArm(args.port)
        arm.configure()
        torque_on = arm.torque_is_on()
        if torque_on:
            arm.hold()                       # already holding: make sure the goals are where it is
        angles, loads = arm.read()
    except BusError as e:
        sys.exit(f"ERROR: {e}")
    targets = angles.copy()
    ui = dict(homing=False, note="", torque=torque_on, lost=0)

    def set_torque(on):
        try:
            if on:
                arm.hold()
            else:
                arm.release()
            ui["torque"] = on
            ui["note"] = "Holding." if on else "Torque OFF: the arm is limp."
        except BusError as e:
            ui["note"] = f"Couldn't change torque: {e}"

    if not glfw.init():
        raise RuntimeError("could not start GLFW")
    window = glfw.create_window(1280, 860, "Talos: real arm", None, None)
    glfw.make_context_current(window)
    glfw.swap_interval(1)
    cam, opt, scene = mujoco.MjvCamera(), mujoco.MjvOption(), mujoco.MjvScene(m, maxgeom=4000)
    ctx = mujoco.MjrContext(m, mujoco.mjtFontScale.mjFONTSCALE_150)
    cam.lookat[:] = (0.1, 0, 0.17)
    cam.distance, cam.azimuth, cam.elevation = 0.95, 135, -18
    mouse = dict(x=0.0, y=0.0)

    def on_move(_, x, y):
        dx, dy = x - mouse["x"], y - mouse["y"]
        mouse.update(x=x, y=y)
        left = glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS
        right = glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_RIGHT) == glfw.PRESS
        if left or right:
            action = mujoco.mjtMouse.mjMOUSE_ROTATE_V if left else mujoco.mjtMouse.mjMOUSE_MOVE_V
            mujoco.mjv_moveCamera(m, action, dx / glfw.get_window_size(window)[1],
                                  dy / glfw.get_window_size(window)[1], scene, cam)

    def on_scroll(_, __, dy):
        mujoco.mjv_moveCamera(m, mujoco.mjtMouse.mjMOUSE_ZOOM, 0, -0.05 * dy, scene, cam)

    def on_key(_, key, __, action, ___):
        nonlocal targets
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_SPACE:
            targets, ui["homing"], ui["note"] = angles.copy(), False, "Stopped: holding here."
        elif key == glfw.KEY_R and ui["torque"]:
            ui["homing"], ui["note"] = True, "Going to the ready pose..."
        elif key == glfw.KEY_T:
            set_torque(not ui["torque"])
            targets = angles.copy()

    glfw.set_cursor_pos_callback(window, on_move)
    glfw.set_scroll_callback(window, on_scroll)
    glfw.set_key_callback(window, on_key)

    keys_names = JOINTS + ["stop, hold here", "ready pose", "torque on / off", "quit (keeps holding)"]
    keys_text = [f"{key_label(a)} / {key_label(b)}" for a, b in KEYMAP.values()] + ["Space", "R", "T", "Esc"]
    last = glfw.get_time()
    while not glfw.window_should_close(window):
        now = glfw.get_time()
        frame, last = min(now - last, 0.05), now
        try:
            angles, loads = arm.read()
            ui["lost"] = 0
        except BusError:
            ui["lost"] += 1
        if not ui["lost"] and ui["torque"]:
            pressed = {j: (glfw.get_key(window, a) == glfw.PRESS) - (glfw.get_key(window, b) == glfw.PRESS)
                       for j, (a, b) in KEYMAP.items()}
            if any(pressed.values()):
                ui["homing"] = False
            targets, note = step_targets(targets, angles, pressed, ui["homing"], ready, frame, arm, check)
            if note:
                ui["note"] = note
            if ui["homing"] and np.abs(targets - ready).max() < np.radians(0.5):
                ui["homing"], ui["note"] = False, "At the ready pose."
            try:
                targets = arm.write(targets)
            except BusError:
                ui["lost"] += 1
        elif not ui["torque"]:
            targets = angles.copy()

        d.qpos[:6] = angles
        mujoco.mj_forward(m, d)
        width, height = glfw.get_framebuffer_size(window)
        view = mujoco.MjrRect(0, 0, width, height)
        mujoco.mjv_updateScene(m, d, opt, None, cam, mujoco.mjtCatBit.mjCAT_ALL, scene)
        mujoco.mjr_render(view, scene, ctx)
        font = mujoco.mjtFontScale.mjFONTSCALE_150
        mujoco.mjr_overlay(font, mujoco.mjtGridPos.mjGRID_TOPLEFT, view, "\n".join(keys_names),
                           "\n".join(keys_text), ctx)
        rows = []
        for i, j in enumerate(JOINTS):
            flag = "" if j == "gripper" else ("   AT LIMIT" if abs(loads[i]) >= 0.95 * TORQUE_PCT[j]
                                             else "   above 1/3 stall" if abs(loads[i]) > CONTINUOUS else "")
            rows.append(f"{np.degrees(angles[i]):6.1f} deg   load {abs(loads[i]):4.0f} %{flag}")
        tip = d.site("tip").xpos * 1000
        names = JOINTS + ["tip (mm)"]
        rows.append(f"x {tip[0]:.0f}   y {tip[1]:.0f}   z {tip[2]:.0f}")
        mujoco.mjr_overlay(font, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, view, "\n".join(names), "\n".join(rows), ctx)
        if ui["lost"]:
            state = "ARM NOT ANSWERING: check the 12 V plug and the USB cable. Nothing is being sent."
        else:
            state = "HOLDING / DRIVING" if ui["torque"] else "LIMP (torque off): press T to hold"
        mujoco.mjr_overlay(font, mujoco.mjtGridPos.mjGRID_TOPRIGHT, view, "REAL ARM", state + "\n" + ui["note"], ctx)
        glfw.swap_buffers(window)
        glfw.poll_events()

    glfw.terminate()
    try:
        if ui["torque"]:
            arm.write(angles)        # hold where it stopped
            print("Quit. The arm is still holding. To let it go limp: support it, run this again and press T.")
        arm.close()
    except BusError:
        pass


if __name__ == "__main__":
    main()
