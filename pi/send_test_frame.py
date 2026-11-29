"""
PMR - End-to-end test: Pi camera -> laptop classifier -> dashboard
--------------------------------------------------------------------------
    export PMR_LAPTOP_URL=http://<laptop-ip>:8000
    python3 send_test_frame.py                    # one webcam frame
    python3 send_test_frame.py leaf.jpg           # an image file instead
    python3 send_test_frame.py --repeat 5         # 5 frames, 1 s apart
    python3 send_test_frame.py --plant 2          # label the scan "Plant 2" on the dashboard
    python3 send_test_frame.py --save             # also keep the frame as test_frame.jpg

Do not run this while teach_and_repeat.py / plant_finder.py is running
(only one program can use the camera).
"""

import argparse
import os
import sys
import time

import cv2

import remote_classifier as rc


def grab_frame(index=int(os.environ.get("PMR_CAMERA", "0"))):
    cap = cv2.VideoCapture(index)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        sys.exit("Could not open the camera (is another program still using it?)")
    frame = None
    for _ in range(10):                      # let auto-exposure settle
        ok, f = cap.read()
        if ok:
            frame = f
        time.sleep(0.05)
    cap.release()
    if frame is None:
        sys.exit("Camera gave no frames")
    return frame


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image", nargs="?")
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--plant", default="test")
    ap.add_argument("--save", action="store_true")
    a = ap.parse_args()

    h = rc.health()
    if not h:
        sys.exit(f"Laptop not reachable at '{rc.LAPTOP_URL or '(PMR_LAPTOP_URL not set)'}'.\n"
                 "Check: same hotspot, server running, Windows firewall rule for port 8000.")
    print(f"Laptop OK: {h['device']}, {len(h['classes'])} classes")

    for i in range(a.repeat):
        if a.image:
            frame = cv2.imread(a.image)
            if frame is None:
                sys.exit(f"Could not read {a.image}")
        else:
            frame = grab_frame()
        if a.save:
            cv2.imwrite("test_frame.jpg", frame)
        t0 = time.time()
        name, conf = rc.classify_remote(frame, plant=a.plant)
        print(f"[{i + 1}/{a.repeat}] {name}  conf {conf:.2f}   round trip {time.time() - t0:.2f}s")
        if i + 1 < a.repeat:
            time.sleep(1.0)


if __name__ == "__main__":
    main()
