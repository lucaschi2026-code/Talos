"""Show the phone's picture on the laptop, with the markers, the arm's grid and the creeper drawn on it.

    control\\run.bat ..\\cv\\see_markers.py

Scan the QR code with the phone (same Wi-Fi), let Safari past the certificate warning, tap Start.
Point at the table with the mouse to read a spot's position in the arm's frame. Never talks to the arm.

    S     save the picture to cv/pictures/
    Esc   quit
"""

import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from find_markers import MarkerFinder  # noqa: E402
from find_object import HEIGHT, camera_position, find, lifted  # noqa: E402
from phone_camera import PORT, PhoneCamera  # noqa: E402

WINDOW = "Talos: camera"
OFF_BY = {True: 8, False: 15}   # mm: worth a warning, with the tape-measured layout / with touches alone
SHOWN = (1280, 720)     # px: the biggest the picture is drawn, if the screen's size isn't known
GREEN, RED, YELLOW, WHITE, BLACK = (80, 220, 80), (60, 60, 240), (0, 220, 255), (255, 255, 255), (0, 0, 0)
JAW = 30                # mm: how far the line across the grip place is drawn to each side


def fitting(img, text, x, scale):
    """The scale at which the text ends inside the picture: smaller if it has to be, but still readable."""
    width = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 5)[0][0]
    return scale * min(1.0, max(0.5, (img.shape[1] - x - 10) / max(width, 1)))


def write(img, text, at, colour=WHITE, scale=0.8):
    scale = fitting(img, text, at[0], scale)
    cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, scale, BLACK, 5, cv2.LINE_AA)
    cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, scale, colour, 2, cv2.LINE_AA)


def limit(finder):
    return OFF_BY[finder.centres is not finder.touched]


def summary(finder, found, table):
    """(one line on how it's going, is it good?)"""
    missing = sorted(set(finder.centres) - set(found))
    if missing:
        return f"Sees {len(found)} of {len(finder.centres)} markers. Missing: {', '.join(map(str, missing))}", False
    if table is None:
        return "Sees all 4, but the picture doesn't make sense", False
    worst = max(table.offsets, key=table.offsets.get)
    if table.offsets[worst] > limit(finder):
        return f"Sees all 4, but marker {worst} is {table.offsets[worst]:.0f} mm from where it should be", False
    return f"Good: sees all 4, markers match within {table.offsets[worst]:.0f} mm", True


def where(x, y):
    return f"{x:.0f} mm forward, {abs(y):.0f} mm {'left' if y >= 0 else 'right'}"


def draw_creeper(out, creeper, table, shape, scale):
    """Its outline, the grip place, the line the jaws close along, and an arrow towards its head."""
    camera = camera_position(table, shape)

    def px(points):
        return (table.pixel(lifted(points, HEIGHT / 2, camera)) * scale).round().astype(int)

    cv2.polylines(out, [(table.pixel(creeper.outline) * scale).round().astype(int)], True, YELLOW, 2, cv2.LINE_AA)
    ahead = np.array([np.cos(creeper.along), np.sin(creeper.along)])
    across = np.array([-ahead[1], ahead[0]])
    a, b, grip, head = px([creeper.grip - across * JAW, creeper.grip + across * JAW, creeper.grip,
                           creeper.grip + ahead * 45]).tolist()
    cv2.line(out, a, b, RED, 3, cv2.LINE_AA)
    cv2.arrowedLine(out, grip, head, WHITE, 2, cv2.LINE_AA, tipLength=0.25)
    cv2.circle(out, grip, 7, RED, -1, cv2.LINE_AA)


def screen_room():
    """(width, height) a picture can have and still fit on the screen with its title bar and the taskbar."""
    try:
        import ctypes
        import ctypes.wintypes
        area = ctypes.wintypes.RECT()
        if ctypes.windll.user32.SystemParametersInfoW(0x30, 0, ctypes.byref(area), 0):      # SPI_GETWORKAREA
            return area.right - area.left - 20, area.bottom - area.top - 50
    except (ImportError, AttributeError):
        pass
    return SHOWN


def draw(img, finder, found, table, mouse=None, room=SHOWN, thing=None, name="creeper", mark=draw_creeper):
    """The whole picture, scaled to fit in `room`, with everything drawn on it. mark draws the thing found.
    name=None: say nothing about a thing."""
    scale = min(1.0, room[0] / img.shape[1], room[1] / img.shape[0])
    out = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else img.copy()
    if table is not None:
        # A 100 mm grid over the pick area: 0 to 300 forward, 200 to each side
        lines = [((x, -200), (x, 200)) for x in range(0, 301, 100)] + \
                [((0, y), (300, y)) for y in range(-200, 201, 100)]
        for ends in lines:
            a, b = (table.pixel(ends) * scale).round().astype(int).tolist()
            cv2.line(out, a, b, (160, 160, 160), 1, cv2.LINE_AA)
    for i, corners in found.items():
        c = (corners * scale).astype(int)
        off = table.offsets.get(i, 0) if table else 0
        colour = RED if off > limit(finder) else GREEN
        cv2.polylines(out, [c], True, colour, 3, cv2.LINE_AA)
        write(out, str(i), tuple(int(v) for v in c.mean(axis=0) - (8, -8)), colour)
    if thing is not None and table is not None:
        mark(out, thing, table, img.shape, scale)
    text, good = summary(finder, found, table)
    write(out, text, (15, 35), GREEN if good else YELLOW)
    if table is not None and name:
        write(out, f"{name}: {where(*thing.grip)}" if thing else f"no {name}", (15, out.shape[0] - 50),
              GREEN if thing else YELLOW)
    if table is not None and mouse is not None:
        x, y = table.mm([np.array(mouse) / scale])[0]
        write(out, f"mouse: {where(x, y)}", (15, out.shape[0] - 20))
    return out


def waiting(cam):
    img = np.full((620, 1000, 3), 255, np.uint8)
    img[110:530, 40:460] = cam.qr(420)
    lines = ["1. Phone on the same Wi-Fi as this laptop", "2. Scan the code with the Camera app",
             "3. Safari warns about the certificate:", "   Show Details > visit this website", "4. Tap Start camera, then Allow",
             "", "Or type this into Safari:", cam.url]
    for k, line in enumerate(lines):
        cv2.putText(img, line, (490, 150 + 48 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.62, BLACK, 1, cv2.LINE_AA)
    cv2.putText(img, "Connect the phone", (40, 70), cv2.FONT_HERSHEY_SIMPLEX, 1.3, BLACK, 3, cv2.LINE_AA)
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=PORT, help=f"network port for the phone's page (default {PORT})")
    args = ap.parse_args()
    finder, mouse = MarkerFinder(), [None]
    with PhoneCamera(port=args.port) as cam:
        print(f"On the phone, open {cam.url}", flush=True)
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WINDOW, lambda e, x, y, *_: mouse.__setitem__(0, (x, y)))
        number, picture, found, table, last, room = 0, None, {}, None, "", screen_room()
        creeper, told = None, None      # told: the grip place last printed
        cv2.imshow(WINDOW, waiting(cam))
        while True:
            new, number = cam.read(number)
            if new is not None:
                picture, found = new, finder.detect(new)
                table = finder.fit(found)
                creeper = find(new, table) if table else None
                cam.status, _ = summary(finder, found, table)
                if cam.status != last:
                    last = cam.status
                    print(f"{new.shape[1]}x{new.shape[0]}: {last}",
                          {i: round(v, 1) for i, v in table.offsets.items()} if table else "", flush=True)
                if creeper and (told is None or np.hypot(*(creeper.grip - told)) > 5):
                    told = creeper.grip
                    print(f"Creeper: grip at {where(*told)}, head towards {np.degrees(creeper.along):.0f} deg, "
                          f"{creeper.width:.0f} mm wide there for {creeper.room:.0f} mm", flush=True)
            if picture is not None:
                shown = draw(picture, finder, found, table, mouse[0], room, creeper)
                if cam.age() > 2:
                    write(shown, "No picture from the phone: keep the page open", (15, 75), RED)
                cv2.imshow(WINDOW, shown)
            key = cv2.waitKey(20) & 0xFF
            if key == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in (ord("s"), ord("S")) and picture is not None:
                folder = HERE / "pictures"
                folder.mkdir(exist_ok=True)
                path = folder / f"{time.strftime('%Y%m%d_%H%M%S')}.png"
                cv2.imwrite(str(path), picture)
                print(f"Saved {path}", flush=True)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
