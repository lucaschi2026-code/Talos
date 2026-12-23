"""Check the phone link and the marker maths with made-up pictures. No phone, arm or window.

    control\\run.bat ..\\cv\\test_see_markers.py
"""

import http.client
import json
import ssl
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from find_markers import MarkerFinder  # noqa: E402
from find_object import camera_position, find, lifted, lower  # noqa: E402
from phone_camera import PhoneCamera  # noqa: E402
from see_markers import draw, summary  # noqa: E402

fails = []


def check(ok, what):
    print(("  ok   " if ok else "  FAIL ") + what)
    if not ok:
        fails.append(what)


TRUE = {0: (284, 173, 4), 1: (302, -164, -6), 2: (49, 261, 8), 3: (91, -241, -3)}   # mm, mm, deg turned
SIZE = 48.0


def view_from(eye, look=(170, 0, 0), f=1450, shape=(1080, 1920)):
    """3x4 matrix from arm mm (x, y, z) to pixels, for a phone at `eye` pointed at `look`."""
    eye, look = np.array(eye, float), np.array(look, float)
    fwd = (look - eye) / np.linalg.norm(look - eye)
    right = np.cross(fwd, [0, 0, 1])
    right /= np.linalg.norm(right)
    R = np.array([right, np.cross(fwd, right), fwd])
    K = np.array([[f, 0, shape[1] / 2], [0, f, shape[0] / 2], [0, 0, 1]])
    return K @ np.column_stack([R, -R @ eye])


def table_picture(eye, look=(170, 0, 0), f=1450, shape=(1080, 1920), skip=()):
    """A phone's view of the markers from `eye` (mm, arm frame), and the exact mm -> pixel matrix."""
    H = view_from(eye, look, f, shape)[:, [0, 1, 3]]
    big = 2
    img = np.full((shape[0] * big, shape[1] * big), 185, np.uint8)
    book = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    px = 300
    for i, (x, y, turn) in TRUE.items():
        if i in skip:
            continue
        paper = np.full((px + 100, px + 100), 255, np.uint8)
        paper[50:-50, 50:-50] = cv2.aruco.generateImageMarker(book, i, px)
        c, s = np.cos(np.radians(turn)), np.sin(np.radians(turn))
        k = SIZE / px       # paper pixel centre (u, v) -> table: up the paper is forward, left is left
        mid = (px + 100 - 1) / 2
        A = np.array([[0, -k, k * mid], [-k, 0, k * mid], [0, 0, 1]])
        M = np.diag([big, big, 1.0]) @ H @ np.array([[c, -s, x], [s, c, y], [0, 0, 1]]) @ A
        size = (img.shape[1], img.shape[0])
        mask = cv2.warpPerspective(np.full_like(paper, 255), M, size)
        img = np.where(mask > 127, cv2.warpPerspective(paper, M, size, flags=cv2.INTER_LINEAR), img)
    img = cv2.GaussianBlur(cv2.resize(img, shape[::-1], interpolation=cv2.INTER_AREA), (0, 0), 0.8)
    noisy = img * 0.8 + 15 + np.random.default_rng(3).normal(0, 4, img.shape)
    return cv2.cvtColor(np.clip(noisy, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR), H


# A stand-in for the creeper on its back: (from, to along it; half width; bottom, top), mm from its neck's middle
BOXES = [(13, 48, 17.5, 0, 35), (-13, 13, 11, 5, 27), (-37, -13, 17.5, 0, 33)]


def add_creeper(img, P, at, head):
    """Draw it on a picture: neck at `at`, head pointing `head` degrees from forward towards left."""
    c, s = np.cos(np.radians(head)), np.sin(np.radians(head))
    img = img.copy()
    for a0, a1, half, z0, z1 in BOXES:
        q = np.array([[at[0] + c * a - s * b, at[1] + s * a + c * b, z, 1]
                      for a in (a0, a1) for b in (-half, half) for z in (z0, z1)]) @ P.T
        cv2.fillConvexPoly(img, cv2.convexHull((q[:, :2] / q[:, 2:]).round().astype(np.int32)), (40, 190, 90))
    return img


def finder_with(touches, ruler=None):
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "m.json"
        path.write_text(json.dumps(dict(dictionary="DICT_4X4_50", size_mm=SIZE, ruler_mm=ruler or {}, markers={
            str(i): dict(centre_mm=[*t, 0]) for i, t in touches.items()})))
        return MarkerFinder(path)


exact = {i: t[:2] for i, t in TRUE.items()}
touched = {0: (287, 171), 1: (300, -167), 2: (46, 263), 3: (93, -244)}      # a few mm out, like real touches
grid = np.array([(x, y) for x in (130, 190, 260) for y in (-150, 0, 150)], float)

for name, eye in (("60 deg down", (720, 0, 950)), ("45 deg down, off to one side", (950, 250, 800))):
    picture, H = table_picture(eye)
    truth_px = cv2.perspectiveTransform(grid.reshape(-1, 1, 2), H).reshape(-1, 2)
    for label, touches, limit in (("exact touches", exact, 2.0), ("touches a few mm out", touched, 4.0)):
        finder = finder_with(touches)
        found = finder.detect(picture)
        table = finder.fit(found) if len(found) == 4 else None
        worst = np.hypot(*(table.mm(truth_px) - grid).T).max() if table else np.inf
        good = table is not None and summary(finder, found, table)[1]
        check(good and worst < limit, f"{name}, {label}: spots on the table within {limit:.0f} mm (worst {worst:.1f})")

picture, H = table_picture((720, 0, 950))
for off, want in ((43, "flagged"), (20, "flagged")):
    finder = finder_with({**exact, 3: (exact[3][0] - off, exact[3][1])})
    found = finder.detect(picture)
    text, good = summary(finder, found, finder.fit(found))
    check(not good, f"marker 3 touched {off} mm out is {want}: \"{text}\"")

tape = {f"{a}-{b}": round(float(np.hypot(*np.subtract(exact[a], exact[b])))) for a in exact for b in exact if a < b}
rough = {0: (290, 168), 1: (296, -166), 2: (45, 264), 3: (98, -239)}        # touches 7 mm out, as on the real arm
gap = np.subtract([rough[i] for i in exact], list(exact.values()))
finder = finder_with(rough, tape)
found = finder.detect(picture)
table = finder.fit(found)
check(max(table.offsets.values()) < 5, f"with tape measurements, rough touches still match ({max(table.offsets.values()):.1f} mm)")
worst = np.hypot(*(table.mm(cv2.perspectiveTransform(grid.reshape(-1, 1, 2), H).reshape(-1, 2)) - grid).T).max()
check(worst < 0.7 * np.hypot(*gap.T).max(), f"and spots come out closer than the touches were ({worst:.1f} mm)")
moved = finder_with(exact, {**tape, "0-3": tape["0-3"] + 12, "1-3": tape["1-3"] + 12, "2-3": tape["2-3"] + 12})
found = moved.detect(picture)
check(not summary(moved, found, moved.fit(found))[1], "a marker about 12 mm from its measured spot is flagged")

finder = finder_with(exact)
off, turned, seen = [], [], 0
# Where the real phone is: 560 mm up, off to the right, held upright
view = dict(eye=(190, -233, 562), look=(190, -20, 0), f=1440, shape=(1920, 1080))
bare, P = table_picture(**view)[0], view_from(**view)
table = finder.fit(finder.detect(bare))
check(np.hypot(*(camera_position(table, bare.shape) - view["eye"])[:2]) < 25, "the camera's own position is worked out")
check(np.allclose(lower(lifted([[200, 50]], 30, np.array(view["eye"])), 30, np.array(view["eye"])), [[200, 50]]),
      "allowing for height works both ways")
for at in ((180, 0), (210, 60), (230, -70), (150, 100)):
    for head in (0, 40, 90, 135, 180, -110, -60):
        spot = find(add_creeper(bare, P, at, head), table)
        if spot:
            seen += 1
            off.append(np.hypot(*(spot.grip - at)))
            turned.append(abs((np.degrees(spot.along) - head + 180) % 360 - 180))
check(seen == 28, f"the creeper is found in every pose ({seen} of 28)")
check(max(off) < 8, f"its neck is found within 8 mm (typical {np.median(off):.1f}, worst {max(off):.1f})")
check(max(turned) < 12, f"and which way its head points (typical {np.median(turned):.0f} deg, worst {max(turned):.0f})")
check(find(bare, table) is None, "no creeper on an empty table")
check(find(add_creeper(bare, P, (325, 0), 0), table) is None, "one hanging out of the pick area is ignored")
spot = find(add_creeper(bare, P, (180, 0), 40), table)
check(draw(bare, finder, finder.detect(bare), table, (300, 300), (700, 1240), spot).shape[0] <= 1240, "it's drawn on the picture")
picture, H = table_picture((720, 0, 950), skip=(2,))
found = finder.detect(picture)
table = finder.fit(found)
px = cv2.perspectiveTransform(grid.reshape(-1, 1, 2), H).reshape(-1, 2)
worst = np.hypot(*(table.mm(px) - grid).T).max()
text, good = summary(finder, found, table)
check(worst < 3 and not good and "Missing: 2" in text, f"one marker hidden: still works ({worst:.1f} mm), and says so")
check(finder.fit({i: found[i] for i in list(found)[:2]}) is None, "two markers aren't enough")
blank = np.full((1080, 1920, 3), 120, np.uint8)
check(finder.detect(blank) == {} and finder.fit({}) is None, "an empty table finds nothing")
check(draw(picture, finder, found, table, (600, 300)).shape == (720, 1280, 3), "the picture is drawn at window size")
tall = np.rot90(picture).copy()
check(draw(tall, finder, {}, None).shape[0] <= 720, "a picture from an upright phone fits the window's height too")

with tempfile.TemporaryDirectory() as tmp:
    cert_dir = Path(tmp) / "cert"
    with PhoneCamera(address="127.0.0.1", port=0, cert_dir=cert_dir) as cam:
        port = cam.server.server_address[1]
        trust = ssl.create_default_context(cafile=cert_dir / "cert.pem")   # proves the certificate fits the address

        def ask(method, path, body=None):
            c = http.client.HTTPSConnection("127.0.0.1", port, context=trust, timeout=10)
            c.request(method, path, body)
            r = c.getresponse()
            out = r.status, r.read()
            c.close()
            return out

        code, page = ask("GET", f"/{cam.key}")
        check(code == 200 and b"getUserMedia" in page, "the phone's page opens over https")
        cam.status = "hello"
        jpeg = cv2.imencode(".jpg", picture)[1].tobytes()
        code, body = ask("POST", f"/{cam.key}/frame", jpeg)
        got, n = cam.read()
        check(code == 200 and json.loads(body)["status"] == "hello" and got.shape == picture.shape and n == 1,
              "a picture arrives, and the phone gets the status back")
        check(cam.read(n)[0] is None and cam.age() < 5, "the same picture isn't read twice")
        check(ask("POST", "/wrong/frame", b"x")[0] == 404 and ask("GET", "/")[0] == 404 and cam.read(n)[0] is None,
              "without the key, it's refused")
        text = cv2.QRCodeDetector().detectAndDecode(cam.qr())[0]
        check(text == cam.url, "the QR code holds the address")

sys.exit(f"{len(fails)} failed" if fails else 0)
