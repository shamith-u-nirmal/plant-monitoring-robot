"""
PMR - Leaf finder (pan/tilt camera)
--------------------------------------------------------------------------
When the robot has stopped next to a plant, the camera does not just look
straight ahead. It:
  1. SWEEPS a small grid of pan/tilt poses (centre first) and measures, in each
     picture, how much of it is one big green leaf-coloured area, and how sharp it is.
     It stops early if the very first poses already show a big leaf.
  2. Goes to the best pose and CENTRES on the leaf: it measures how far the leaf's
     centre is from the middle of the picture and nudges pan/tilt (a few rounds).
  3. Takes 3 pictures and keeps the sharpest one, which is what gets classified.
  4. Returns the camera to straight ahead for driving.
If no leaf is found anywhere in the sweep it says so and does NOT send a picture
(so the dashboard is not filled with photos of the floor).

The robot body never turns for this, so a taught route stays valid.

NO SERVOS? Use CameraLeafFinder (bottom half of this file, flag --leaf in teach_and_repeat.py):
the camera stays fixed, the leaf is found in the picture, and the picture is CROPPED to the leaf
(a "digital" pan/tilt) before it is classified. Optional --search-turns lets the robot body make
small turns to look for a leaf if none is in view, then turn back to its original heading.

Tools (on the Pi, in the venv):
    python3 leaf_finder.py --analyse photo.jpg        # no hardware: shows what counts as "leaf"
    python3 leaf_finder.py --demo-cam --classify --plant 1   # NO servos: camera only, crop to the leaf
    python3 leaf_finder.py --demo                     # (servos) sweep + centre + save leaf_best.jpg
    python3 leaf_finder.py --demo --classify --plant 1  # ...and send it to the laptop dashboard

Set PAN_SIGN / TILT_SIGN below if the leaf drifts the wrong way while centring.
"""

import argparse
import sys
import time

import cv2
import numpy as np

# ---- camera / servo geometry -------------------------------------------------
HFOV_DEG = 60.0                      # same assumption as marker_vision.py
FRAME_W, FRAME_H = 640, 480
VFOV_DEG = HFOV_DEG * FRAME_H / FRAME_W
# +1 means: RAISING the pan angle turns the camera to the RIGHT, and RAISING the tilt angle
# tilts it UP. Check with pantilt_test.ino (keys d and w). Use -1 if yours is the other way.
PAN_SIGN = 1
TILT_SIGN = 1
PAN_MIN, PAN_MAX, TILT_MIN, TILT_MAX = 10, 170, 40, 140       # must match pmr_esp32.ino

# ---- scan pattern (centre first, then a serpentine grid) ---------------------
PAN_POSES = [90, 65, 115, 40, 140]
TILT_POSES = [90, 70, 110]

# ---- leaf detection ----------------------------------------------------------
HSV_LOW = (28, 45, 40)               # OpenCV hue 0..179: green-yellow ... green
HSV_HIGH = (90, 255, 255)
MIN_BLOB = 0.04                      # largest green area must cover at least 4 % of the picture
GOOD_ENOUGH = 0.30                   # stop sweeping once one pose shows >= 30 % leaf
FIRST_LOOK_TOL = 0.30                # a leaf this close to the middle of the FIRST view needs no sweep
SHARP_REF = 60.0                     # Laplacian variance that counts as "sharp enough"

# ---- centring ----------------------------------------------------------------
CENTER_TOL = 0.12                    # leaf centre within 12 % of half the picture = centred
MAX_REFINE = 4
GAIN = 0.8                           # correct 80 % of the measured error (avoids overshoot)


def analyse(frame):
    """Finds the biggest green area. Returns blob (fraction of picture), centre (px), sharpness."""
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_LOW, HSV_HIGH)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    total = float(np.count_nonzero(mask)) / (h * w)
    blob, cx, cy, contour = 0.0, w / 2.0, h / 2.0, None
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if cnts:
        contour = max(cnts, key=cv2.contourArea)
        blob = cv2.contourArea(contour) / (h * w)
        m = cv2.moments(contour)
        if m["m00"] > 0:
            cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    return {"blob": blob, "total": total, "cx": cx, "cy": cy, "sharp": sharp, "contour": contour,
            "score": blob * min(1.0, sharp / SHARP_REF)}


def annotate(frame, a):
    out = frame.copy()
    if a["contour"] is not None:
        cv2.drawContours(out, [a["contour"]], -1, (0, 255, 0), 2)
    h, w = out.shape[:2]
    cv2.drawMarker(out, (int(a["cx"]), int(a["cy"])), (0, 0, 255), cv2.MARKER_CROSS, 24, 2)
    cv2.drawMarker(out, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 24, 1)
    cv2.putText(out, f"leaf {a['blob'] * 100:.0f}%  sharp {a['sharp']:.0f}", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    return out


def scan_poses():
    """Centre pose first, then the grid in a serpentine order (short servo moves)."""
    yield 90, 90
    for i, t in enumerate(TILT_POSES):
        row = PAN_POSES if i % 2 == 0 else list(reversed(PAN_POSES))
        for p in row:
            if (p, t) != (90, 90):
                yield p, t


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class LeafFinder:
    def __init__(self, robot, cam, log=print):
        self.robot, self.cam, self.log = robot, cam, log
        self.pan, self.tilt = 90.0, 90.0

    def look(self, pan, tilt):
        """Moves the camera and returns once the ESP32 says it has arrived and settled."""
        pan, tilt = clamp(pan, PAN_MIN, PAN_MAX), clamp(tilt, TILT_MIN, TILT_MAX)
        self.robot.send(f"LOOK {pan:.0f} {tilt:.0f}", wait=8.0)
        self.pan, self.tilt = pan, tilt
        return pan, tilt

    def recenter(self):
        self.robot.send("CENTER", wait=8.0)
        self.pan, self.tilt = 90.0, 90.0

    def find_and_capture(self, label="?"):
        """Returns (frame, info). frame is None when no leaf was found."""
        info = {"poses": 0, "found": False, "centred": False, "pan": 90, "tilt": 90, "blob": 0.0}
        best = None                                       # (score, pan, tilt, analysis)
        for p, t in scan_poses():
            self.look(p, t)
            frame = self.cam.grab()
            if frame is None:
                continue
            a = analyse(frame)
            info["poses"] += 1
            self.log(f"   scan pan {p:3.0f} tilt {t:3.0f}: leaf {a['blob'] * 100:4.1f}%  sharp {a['sharp']:5.0f}")
            if best is None or a["score"] > best[0]:
                best = (a["score"], p, t, a)
            if a["blob"] >= GOOD_ENOUGH and a["sharp"] >= SHARP_REF:
                break                                     # a big, sharp leaf already: stop sweeping
            if info["poses"] == 1 and a["blob"] >= 2 * MIN_BLOB and a["sharp"] >= SHARP_REF / 2:
                h, w = frame.shape[:2]                    # straight ahead already shows a leaf near the middle
                if abs(a["cx"] - w / 2.0) < FIRST_LOOK_TOL * w / 2.0 and abs(a["cy"] - h / 2.0) < FIRST_LOOK_TOL * h / 2.0:
                    self.log("   leaf already in view straight ahead: no sweep needed")
                    break

        if best is None or best[3]["blob"] < MIN_BLOB:
            self.log(f"   plant {label}: no leaf found in {info['poses']} poses")
            self.recenter()
            return None, info

        info["found"] = True
        _, p, t, a = best
        for i in range(MAX_REFINE):                      # centre on the leaf
            self.look(p, t)
            frame = self.cam.grab()
            if frame is None:
                break
            a = analyse(frame)
            if a["blob"] < MIN_BLOB:
                break
            h, w = frame.shape[:2]
            ex = (a["cx"] - w / 2.0) / (w / 2.0)          # + = leaf is right of centre
            ey = (a["cy"] - h / 2.0) / (h / 2.0)          # + = leaf is below centre
            if abs(ex) < CENTER_TOL and abs(ey) < CENTER_TOL:
                info["centred"] = True
                break
            p = clamp(p + PAN_SIGN * ex * (HFOV_DEG / 2.0) * GAIN, PAN_MIN, PAN_MAX)
            t = clamp(t - TILT_SIGN * ey * (VFOV_DEG / 2.0) * GAIN, TILT_MIN, TILT_MAX)
        self.look(p, t)

        shots = []                                        # 3 pictures, keep the sharpest
        for _ in range(3):
            f = self.cam.grab()
            if f is not None:
                shots.append((analyse(f), f))
            time.sleep(0.15)
        if not shots:
            self.recenter()
            return None, info
        a, frame = max(shots, key=lambda s: s[0]["sharp"])
        info.update(pan=p, tilt=t, blob=a["blob"])
        self.log(f"   plant {label}: leaf at pan {p:.0f} tilt {t:.0f} "
                 f"({a['blob'] * 100:.0f}% of picture, {'centred' if info['centred'] else 'not fully centred'})")
        self.recenter()
        return frame, info


# ------------------------------------------------------------------ camera-only mode (no servos)
def crop_to_leaf(frame, a, margin=0.25, min_side=160):
    """Square crop around the biggest green area (with a margin), like zooming in on the leaf."""
    h, w = frame.shape[:2]
    if a["contour"] is None:
        return frame
    x, y, bw, bh = cv2.boundingRect(a["contour"])
    side = max(bw, bh) * (1 + 2 * margin)
    side = int(min(max(side, min_side), min(h, w)))
    cx, cy = x + bw / 2.0, y + bh / 2.0
    x0 = int(clamp(cx - side / 2.0, 0, w - side))
    y0 = int(clamp(cy - side / 2.0, 0, h - side))
    return frame[y0:y0 + side, x0:x0 + side]


class CameraLeafFinder:
    """Fixed camera. Finds the leaf in the picture and crops to it.
    search_turns > 0: if no leaf is in view, the robot body turns a little (turn_deg, then the
    other way, then wider...) to look for one, takes the picture, and turns back to its heading."""

    def __init__(self, robot=None, cam=None, search_turns=0, turn_deg=25, log=print):
        self.robot, self.cam, self.log = robot, cam, log
        self.search_turns = search_turns if robot is not None else 0
        self.turn_deg = turn_deg
        self.net = 0.0                                    # degrees turned away from the start heading (+ = right)

    def _best_shot(self, n=3):
        shots = []
        for _ in range(n):
            f = self.cam.grab()
            if f is not None:
                shots.append((analyse(f), f))
            time.sleep(0.12)
        return max(shots, key=lambda s: s[0]["sharp"]) if shots else (None, None)

    def _turn_to(self, target):
        delta = target - self.net
        if abs(delta) < 5:
            return
        self.robot.last_turn = None
        cmd = ("RIGHT" if delta > 0 else "LEFT") + f" {abs(delta):.0f}"
        self.robot.send(cmd, wait=4 + abs(delta) * 0.12 + 2)
        measured = self.robot.last_turn                   # signed, + = left (from the MPU)
        self.net += (-measured) if measured is not None else delta

    def find_and_capture(self, label="?"):
        """Returns (frame, info). frame is the leaf crop, or None when no leaf was found."""
        offsets = [0.0] + [(1 if i % 2 else -1) * self.turn_deg * ((i + 1) // 2)
                           for i in range(1, self.search_turns + 1)]
        info = {"found": False, "offset": 0.0, "blob": 0.0}
        cands = []                                        # (weight, offset, analysis, crop)
        try:
            for off in offsets:
                if off != 0.0:
                    self._turn_to(off)
                a, frame = self._best_shot()
                if frame is None:
                    continue
                where = "straight ahead" if off == 0.0 else f"turned {off:+.0f} deg"
                self.log(f"   look {where}: leaf {a['blob'] * 100:4.1f}%  sharp {a['sharp']:5.0f}")
                if a["blob"] >= MIN_BLOB:
                    w = frame.shape[1]
                    ex = (a["cx"] - w / 2.0) / (w / 2.0)            # -1 .. +1 across the picture
                    weight = a["score"] * (1.0 - min(1.0, abs(ex)))  # a leaf cut off at the edge counts for less
                    cands.append((weight, off, a, crop_to_leaf(frame, a)))
                    if abs(ex) < 0.5:
                        break                                       # leaf well placed in the picture: stop looking
            if not cands:
                self.log(f"   plant {label}: no leaf found")
                return None, info
            _, off, a, crop = max(cands, key=lambda c: c[0])
            info.update(found=True, offset=off, blob=a["blob"])
            self.log(f"   plant {label}: leaf found ({a['blob'] * 100:.0f}% of picture), "
                     f"cropped to {crop.shape[1]}x{crop.shape[0]}")
            return crop, info
        finally:
            if self.robot is not None and abs(self.net) >= 5:
                self._turn_to(0.0)                        # always face the original way again


# ------------------------------------------------------------------ command line tools
def run_analyse(path):
    img = cv2.imread(path)
    if img is None:
        sys.exit(f"Could not read {path}")
    a = analyse(img)
    print(f"largest green area: {a['blob'] * 100:.1f}% of the picture (need >= {MIN_BLOB * 100:.0f}%), "
          f"total green {a['total'] * 100:.1f}%, sharpness {a['sharp']:.0f}")
    print("verdict:", "leaf found" if a["blob"] >= MIN_BLOB else "no leaf (area too small)")
    cv2.imwrite("leaf_analysis.jpg", annotate(img, a))
    print("saved leaf_analysis.jpg (green outline = what counts as leaf, red cross = its centre)")
    if a["blob"] >= MIN_BLOB:
        crop = crop_to_leaf(img, a)
        cv2.imwrite("leaf_crop.jpg", crop)
        print(f"saved leaf_crop.jpg ({crop.shape[1]}x{crop.shape[0]}): this is the picture that gets classified in --leaf mode")


def run_demo(port, classify_it, plant):
    import teach_and_repeat as tr                          # reuses the ESP32 / camera classes
    cam = tr.Camera()
    robot = tr.Robot(port)
    try:
        finder = LeafFinder(robot, cam)
        frame, info = finder.find_and_capture(plant)
        if frame is None:
            print("No leaf found. Try a closer leaf, better light, or tune HSV_LOW/HSV_HIGH (use --analyse on a photo).")
            return
        cv2.imwrite("leaf_best.jpg", annotate(frame, analyse(frame)))
        print("saved leaf_best.jpg", info)
        if classify_it:
            import remote_classifier
            name, conf = remote_classifier.classify_remote(frame, plant=plant)
            print(f"classified: {name} ({conf:.2f}) - check the dashboard")
    finally:
        robot.close()
        cam.close()


def run_cam_demo(port, classify_it, plant, search_turns, search_deg):
    import teach_and_repeat as tr
    cam = tr.Camera()
    robot = tr.Robot(port) if search_turns > 0 else None     # the ESP32 is only needed for body turns
    try:
        finder = CameraLeafFinder(robot, cam, search_turns=search_turns, turn_deg=search_deg)
        frame, info = finder.find_and_capture(plant)
        if frame is None:
            print("No leaf found. Try a closer leaf, better light, or tune HSV_LOW/HSV_HIGH (use --analyse on a photo).")
            return
        cv2.imwrite("leaf_best.jpg", frame)
        print("saved leaf_best.jpg (the crop that is classified)", info)
        if classify_it:
            import remote_classifier
            name, conf = remote_classifier.classify_remote(frame, plant=plant)
            print(f"classified: {name} ({conf:.2f}) - check the dashboard")
    finally:
        if robot is not None:
            robot.close()
        cam.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--analyse", metavar="IMAGE")
    ap.add_argument("--demo-cam", action="store_true", help="camera only: find the leaf, crop, optionally classify")
    ap.add_argument("--search-turns", type=int, default=0, help="body turns to look for a leaf (needs the ESP32)")
    ap.add_argument("--search-deg", type=float, default=25)
    ap.add_argument("--demo", action="store_true")
    ap.add_argument("--classify", action="store_true")
    ap.add_argument("--plant", default="demo")
    ap.add_argument("--port", default=__import__("os").environ.get("PMR_ESP32_PORT", "/dev/ttyUSB1"))
    a = ap.parse_args()
    if a.analyse:
        run_analyse(a.analyse)
    elif a.demo_cam:
        run_cam_demo(a.port, a.classify, a.plant, a.search_turns, a.search_deg)
    elif a.demo:
        run_demo(a.port, a.classify, a.plant)
    else:
        ap.print_help()
