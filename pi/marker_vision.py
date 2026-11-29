"""
PMR - Marker vision (finds the plant markers with the USB webcam)
--------------------------------------------------------------------------
A printed ArUco marker (4x4 dictionary, IDs 1-3) sits on each plant pot.
This module runs the camera in a background thread and, for every marker
it sees, works out:
  * bearing_deg  - direction relative to the camera axis
                   (0 = straight ahead, + = to the RIGHT, - = to the LEFT)
  * distance_cm  - rough distance, from the marker's apparent size
  * id           - which plant it is

No depth camera needed: direction comes from where the marker is in the
image, distance from how big it looks. The LiDAR gives the precise
distance when the robot is close.

Tools (run on the Pi, inside the venv):
    python3 marker_vision.py --selftest          # checks OpenCV's ArUco works (no camera needed)
    python3 marker_vision.py --live 15           # print what the camera sees for 15 s
    python3 marker_vision.py --snap              # save marker_snap.jpg with detections drawn
    python3 marker_vision.py --calibrate 100     # marker held 100 cm away -> saves marker_calib.json
    python3 marker_vision.py --save-marker 1     # write marker_1.png (to print yourself)
"""

import argparse
import collections
import json
import math
import os
import sys
import threading
import time

import cv2
import numpy as np

# ---------------------------------------------------------------- settings
CAMERA_INDEX = int(os.environ.get("PMR_CAMERA", "0"))   # PMR_CAMERA, set by find_ports.py
FRAME_W, FRAME_H = 640, 480
HFOV_DEG = 60.0           # rough horizontal field of view; --calibrate replaces this
MARKER_SIZE_CM = 15.0     # printed size of the BLACK square, edge to edge
CALIB_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "marker_calib.json")


def _aruco_dict():
    if not hasattr(cv2, "aruco"):
        raise RuntimeError(
            "This OpenCV build has no cv2.aruco. Try: pip install opencv-contrib-python "
            "(or pip install 'opencv-python<5')"
        )
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def _make_detector():
    d = _aruco_dict()
    if hasattr(cv2.aruco, "ArucoDetector"):
        det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
        return lambda gray: det.detectMarkers(gray)
    params = cv2.aruco.DetectorParameters_create()          # older OpenCV API
    return lambda gray: cv2.aruco.detectMarkers(gray, d, parameters=params)


def focal_px_default(frame_w=FRAME_W):
    return (frame_w / 2.0) / math.tan(math.radians(HFOV_DEG / 2.0))


def load_focal_px(frame_w=FRAME_W):
    try:
        with open(CALIB_FILE) as f:
            return float(json.load(f)["focal_px"])
    except Exception:
        return focal_px_default(frame_w)


# ---------------------------------------------------------------- measuring
class Detection:
    def __init__(self, marker_id, bearing_deg, distance_cm, side_px, cx, t):
        self.id = marker_id
        self.bearing_deg = bearing_deg
        self.distance_cm = distance_cm
        self.side_px = side_px
        self.cx = cx
        self.t = t

    def __repr__(self):
        return (f"Marker {self.id}: bearing {self.bearing_deg:+.1f} deg, "
                f"~{self.distance_cm:.0f} cm ({self.side_px:.0f}px)")


def measure(corners, frame_w, focal_px, marker_cm=MARKER_SIZE_CM):
    """corners: 4x2 pixel corners of one marker -> (bearing_deg, distance_cm, side_px, cx)."""
    pts = np.asarray(corners, dtype=np.float32).reshape(4, 2)
    cx = float(pts[:, 0].mean())
    edges = sorted(float(np.linalg.norm(pts[i] - pts[(i + 1) % 4])) for i in range(4))
    side_px = (edges[-1] + edges[-2]) / 2.0     # two longest edges: least affected by viewing angle
    bearing = math.degrees(math.atan((cx - frame_w / 2.0) / focal_px))
    distance = focal_px * marker_cm / max(side_px, 1e-6)
    return bearing, distance, side_px, cx


# ---------------------------------------------------------------- camera thread
class MarkerVision:
    def __init__(self, camera_index=CAMERA_INDEX, start=True):
        self._detect = _make_detector()
        self.focal_px = load_focal_px()
        self._lock = threading.Lock()
        self._frame = None
        self._dets = {}
        self._hist = collections.defaultdict(lambda: collections.deque(maxlen=5))
        self._t = 0.0
        self._running = False
        self.cap = None
        self._thread = None
        if start:
            self.cap = cv2.VideoCapture(camera_index)
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not self.cap.isOpened():
                raise RuntimeError(f"Could not open camera {camera_index}")
            self._running = True
            self._thread = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()

    # pure function (also used by the self-test): frame in -> {id: Detection}
    def process_frame(self, frame, now=None):
        now = time.time() if now is None else now
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        corners, ids, _ = self._detect(gray)
        dets = {}
        if ids is not None:
            w = frame.shape[1]
            for c, mid in zip(corners, ids.flatten()):
                b, d, s, cx = measure(c, w, self.focal_px)
                self._hist[int(mid)].append((now, d))
                recent = [x for (t, x) in self._hist[int(mid)] if now - t < 1.0]
                dets[int(mid)] = Detection(int(mid), b, float(np.median(recent)), s, cx, now)
        return dets

    def _loop(self):
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            dets = self.process_frame(frame)
            with self._lock:
                self._frame = frame
                self._dets = dets
                self._t = time.time()

    def get_detections(self, max_age=0.8):
        """{id: Detection} seen within the last max_age seconds (empty dict if stale)."""
        with self._lock:
            if time.time() - self._t > max_age:
                return {}
            return dict(self._dets)

    def get_frame(self):
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.cap:
            self.cap.release()


# ---------------------------------------------------------------- tools
def draw_marker_png(marker_id, path, px=600):
    img = cv2.aruco.generateImageMarker(_aruco_dict(), marker_id, px)
    img = cv2.copyMakeBorder(img, px // 6, px // 6, px // 6, px // 6, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(path, img)


def selftest():
    """Render a marker, shift it right of centre, and check the maths. No camera needed."""
    vis = MarkerVision(start=False)
    d = _aruco_dict()
    marker = cv2.aruco.generateImageMarker(d, 2, 83)           # 83 px ~ 15 cm marker at 100 cm
    frame = np.full((FRAME_H, FRAME_W, 3), 200, np.uint8)
    x0, y0 = 320 + 100 - 41, 240 - 41                          # marker centre 100 px right of centre
    frame[y0:y0 + 83, x0:x0 + 83] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
    dets = vis.process_frame(frame)
    if 2 not in dets:
        print("SELFTEST FAILED: marker 2 not detected - this OpenCV's ArUco is not working")
        return 1
    m = dets[2]
    want_b = math.degrees(math.atan(100 / vis.focal_px))
    want_d = vis.focal_px * MARKER_SIZE_CM / 83
    print(f"detected: {m}")
    print(f"expected: bearing about {want_b:+.1f} deg, about {want_d:.0f} cm")
    ok = abs(m.bearing_deg - want_b) < 1.5 and abs(m.distance_cm - want_d) < 0.08 * want_d
    print("SELFTEST PASSED" if ok else "SELFTEST FAILED: numbers are off")
    return 0 if ok else 1


def annotate(frame, dets):
    for m in dets.values():
        x = int(m.cx)
        cv2.line(frame, (x, 0), (x, frame.shape[0]), (0, 255, 0), 1)
        cv2.putText(frame, f"id{m.id} {m.bearing_deg:+.0f}deg {m.distance_cm:.0f}cm",
                    (max(0, x - 80), 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    cv2.line(frame, (frame.shape[1] // 2, 0), (frame.shape[1] // 2, frame.shape[0]), (255, 255, 255), 1)
    return frame


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--live", type=float, metavar="SECONDS")
    ap.add_argument("--snap", action="store_true")
    ap.add_argument("--calibrate", type=float, metavar="DIST_CM")
    ap.add_argument("--save-marker", type=int, metavar="ID")
    a = ap.parse_args()

    if a.selftest:
        sys.exit(selftest())
    if a.save_marker is not None:
        draw_marker_png(a.save_marker, f"marker_{a.save_marker}.png")
        print(f"wrote marker_{a.save_marker}.png - print it so the BLACK square is {MARKER_SIZE_CM} cm wide")
        return

    vis = MarkerVision()
    time.sleep(1.5)  # let the camera settle
    try:
        if a.live:
            end = time.time() + a.live
            while time.time() < end:
                dets = vis.get_detections()
                print("  ".join(repr(m) for m in dets.values()) or "(no markers)")
                time.sleep(0.3)
        elif a.snap:
            frame = vis.get_frame()
            dets = vis.get_detections()
            cv2.imwrite("marker_snap.jpg", annotate(frame, dets))
            print("saved marker_snap.jpg;", "  ".join(repr(m) for m in dets.values()) or "no markers seen")
        elif a.calibrate:
            vals = []
            for _ in range(30):
                for m in vis.get_detections().values():
                    vals.append(m.side_px)
                time.sleep(0.1)
            if len(vals) < 5:
                sys.exit("Marker not seen often enough - hold it flat, facing the camera, well lit.")
            side = float(np.median(vals))
            focal = side * a.calibrate / MARKER_SIZE_CM
            with open(CALIB_FILE, "w") as f:
                json.dump({"focal_px": focal, "dist_cm": a.calibrate, "marker_cm": MARKER_SIZE_CM}, f)
            print(f"marker is {side:.1f}px at {a.calibrate:.0f} cm -> focal_px = {focal:.1f} (saved to {CALIB_FILE})")
    finally:
        vis.stop()


if __name__ == "__main__":
    main()
