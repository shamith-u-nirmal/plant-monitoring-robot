"""
PMR - Remote classifier client (Pi -> laptop)
--------------------------------------------------------------------------
Sends a camera frame to laptop_server.py and returns (class_name, confidence).
The plant label travels with the photo so the dashboard knows which plant it was.
If the laptop cannot be reached it falls back to the local NCNN model
(leaf_classifier.py) so a dropped hotspot does not kill the run.

On the Pi, once per session:
    export PMR_LAPTOP_URL=http://<laptop-ip>:8000
Optional:  export PMR_TIMEOUT=10
"""

import json
import os
import urllib.request

import cv2

LAPTOP_URL = os.environ.get("PMR_LAPTOP_URL", "").rstrip("/")
TIMEOUT_S = float(os.environ.get("PMR_TIMEOUT", "10"))
JPEG_QUALITY = 90


def health(url=None, timeout=3.0):
    """The laptop's /health dict, or None if unreachable."""
    url = (url or LAPTOP_URL).rstrip("/")
    if not url:
        return None
    try:
        with urllib.request.urlopen(url + "/health", timeout=timeout) as r:
            return json.loads(r.read().decode())
    except Exception:
        return None


def classify_remote(frame_bgr, plant=None, url=None, timeout=None):
    """Returns (class_name, confidence). Raises on any network/server problem."""
    url = (url or LAPTOP_URL).rstrip("/")
    if not url:
        raise RuntimeError("PMR_LAPTOP_URL is not set")
    ok, jpg = cv2.imencode(".jpg", frame_bgr, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    if not ok:
        raise RuntimeError("could not JPEG-encode the frame")
    headers = {"Content-Type": "image/jpeg"}
    if plant is not None:
        headers["X-Plant"] = str(plant)
    req = urllib.request.Request(url + "/classify", data=jpg.tobytes(), method="POST", headers=headers)
    with urllib.request.urlopen(req, timeout=timeout or TIMEOUT_S) as r:
        out = json.loads(r.read().decode())
    if "error" in out:
        raise RuntimeError(out["error"])
    return out["top1"], float(out["conf"])


def notify_scanning(plant):
    """Tell the dashboard 'plant X is being scanned right now' (best effort, never raises)."""
    if not LAPTOP_URL:
        return
    try:
        req = urllib.request.Request(LAPTOP_URL + "/api/event", data=json.dumps({"scanning": str(plant)}).encode(),
                                     method="POST", headers={"Content-Type": "application/json"})
        urllib.request.urlopen(req, timeout=2).read()
    except Exception:
        pass


def build():
    """Returns classify(frame_bgr, plant=None) -> (name, conf): laptop first, local NCNN as backup."""
    local = {"fn": None, "tried": False}

    def _local(frame):
        if not local["tried"]:
            local["tried"] = True
            try:
                import leaf_classifier
                local["fn"] = leaf_classifier.classify
            except Exception as e:
                print(f"[CLASSIFIER] no local fallback available ({e})")
        if local["fn"] is None:
            raise RuntimeError("laptop unreachable and no local classifier")
        return local["fn"](frame)

    def classify(frame, plant=None):
        try:
            return classify_remote(frame, plant=plant)
        except Exception as e:
            print(f"[CLASSIFIER] laptop failed ({e}) - using the local model instead")
            return _local(frame)

    h = health()
    if h:
        print(f"[CLASSIFIER] laptop ready at {LAPTOP_URL} ({h.get('device')}, {len(h.get('classes', []))} classes)")
    else:
        print(f"[CLASSIFIER] WARNING: laptop not reachable at '{LAPTOP_URL or 'PMR_LAPTOP_URL not set'}' "
              "- will retry for every plant, then fall back to the local model")
    return classify
