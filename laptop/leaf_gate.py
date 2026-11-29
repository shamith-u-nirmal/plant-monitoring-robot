"""
PMR - Leaf gate for the live view (laptop)
--------------------------------------------------------------------------
The live view must not claim a disease when the camera is looking at the floor.
This finds the biggest green leaf-coloured area in a picture and returns a crop of it,
the same way the Pi's leaf finder does (keep HSV values and MIN_BLOB the same as in
pi/leaf_finder.py). No leaf = no prediction.
"""

import cv2
import numpy as np

HSV_LOW = (28, 45, 40)
HSV_HIGH = (90, 255, 255)
MIN_BLOB = 0.04


def prepare(jpeg):
    """jpeg bytes -> (crop_jpeg, box) or (None, None). box = [x, y, w, h] as fractions of the picture."""
    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError("could not decode the JPEG")
    h, w = img.shape[:2]
    mask = cv2.inRange(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), HSV_LOW, HSV_HIGH)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None, None
    c = max(cnts, key=cv2.contourArea)
    if cv2.contourArea(c) / (h * w) < MIN_BLOB:
        return None, None
    x, y, bw, bh = cv2.boundingRect(c)
    side = int(min(max(max(bw, bh) * 1.5, 160), min(h, w)))
    x0 = int(min(max(x + bw / 2.0 - side / 2.0, 0), w - side))
    y0 = int(min(max(y + bh / 2.0 - side / 2.0, 0), h - side))
    ok, buf = cv2.imencode(".jpg", img[y0:y0 + side, x0:x0 + side])
    return (buf.tobytes(), [x / w, y / h, bw / w, bh / h]) if ok else (None, None)
