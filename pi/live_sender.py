"""
PMR - Live view sender (Pi camera -> laptop dashboard)
--------------------------------------------------------------------------
Sends one camera snapshot every second or so to the dashboard's "Live view"
page, where the laptop also classifies it. Snapshots instead of video, so it
stays smooth over a hotspot.

Two ways to use it:
  1) While the robot runs a route (shares the camera with teach_and_repeat.py):
        python3 teach_and_repeat.py replay --live
  2) On its own (e.g. while you drive by hand with esp32_manual_test.py):
        export PMR_LAPTOP_URL=http://<laptop-ip>:8000
        python3 live_sender.py                  # 1 snapshot per second
        python3 live_sender.py --interval 2 --no-classify

Only one program can use the camera at a time, so do not run the standalone
version together with teach_and_repeat.py or plant_finder.py.
"""

import argparse
import os
import sys
import threading
import time
import urllib.request

import cv2

JPEG_QUALITY = 70


class LiveSender(threading.Thread):
    """snap_fn() returns one BGR frame (or None). Runs until stop() is called."""

    def __init__(self, snap_fn, url, interval=1.0, classify=True):
        super().__init__(daemon=True)
        self.snap_fn = snap_fn
        self.url = url.rstrip("/") + "/live" + ("" if classify else "?classify=0")
        self.interval = max(0.2, interval)
        self._stop_evt = threading.Event()
        self._ok = None                                   # last send succeeded? (to print only changes)

    def run(self):
        while not self._stop_evt.is_set():
            t0 = time.time()
            try:
                frame = self.snap_fn()
                if frame is not None:
                    ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
                    if ok:
                        req = urllib.request.Request(self.url, data=jpg.tobytes(), method="POST",
                                                     headers={"Content-Type": "image/jpeg"})
                        urllib.request.urlopen(req, timeout=4).read()
                        self._report(True)
            except Exception as e:
                self._report(False, e)
            self._stop_evt.wait(max(0.0, self.interval - (time.time() - t0)))

    def _report(self, ok, err=None):
        if ok != self._ok:
            print("[LIVE] sending snapshots to the dashboard" if ok else f"[LIVE] laptop not reachable ({err}), retrying")
            self._ok = ok

    def stop(self):
        self._stop_evt.set()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--interval", type=float, default=1.0, help="seconds between snapshots")
    ap.add_argument("--no-classify", action="store_true", help="show the picture only, no live prediction")
    ap.add_argument("--camera", type=int, default=int(os.environ.get("PMR_CAMERA", "0")))
    a = ap.parse_args()

    url = os.environ.get("PMR_LAPTOP_URL", "")
    if not url:
        sys.exit("Set PMR_LAPTOP_URL first, e.g. export PMR_LAPTOP_URL=http://<laptop-ip>:8000")

    cap = cv2.VideoCapture(a.camera)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        sys.exit("Could not open the camera (is another program using it?)")

    def snap():
        cap.read()                                        # drop a stale buffered frame
        ok, f = cap.read()
        return f if ok else None

    sender = LiveSender(snap, url, a.interval, classify=not a.no_classify)
    sender.start()
    print(f"Sending a snapshot every {a.interval:g} s to {url}  (open the dashboard, Live view). Ctrl+C to stop.")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        sender.stop()
        cap.release()


if __name__ == "__main__":
    main()
