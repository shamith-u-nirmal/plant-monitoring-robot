#!/usr/bin/env python3
"""
PMR - Laptop inference server + dashboard
--------------------------------------------------------------------------
Loads your trained Ultralytics classification model (best.pt) and answers the
Pi. Works with the single-crop models or the combined tomato/chilli/eggplant
model - the class names are read from the model itself.

Run (laptop and Pi on the same hotspot/Wi-Fi), in PowerShell:
    cd plant-monitoring-robot\\laptop
    python laptop_server.py --model ..\\models\\best.pt

Then open the dashboard in a browser:   http://localhost:8000
(on a phone on the same hotspot use the laptop's IP shown below).

Options:
    --model PATH   best.pt (default: newest best.pt found under ~/eggplant)
    --port 8000    --imgsz 224
    --pin 1234     the website then asks for this PIN before it starts the robot
"""

import argparse
import socket
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

import dashboard
import leaf_gate

MODEL = None
DEVICE = "cpu"
IMGSZ = 224


def find_model(explicit):
    if explicit:
        p = Path(explicit).expanduser()
        if not p.exists():
            sys.exit(f"Model not found: {p}")
        return p
    root = Path("~/eggplant").expanduser()
    cands = [p for p in root.rglob("best.pt") if ".venv" not in p.parts] if root.exists() else []
    if not cands:
        sys.exit("No best.pt found. Pass --model \"C:\\path\\to\\best.pt\"")
    return max(cands, key=lambda p: p.stat().st_mtime)


def my_ips():
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ips.add(s.getsockname()[0])
        s.close()
    except Exception:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except Exception:
        pass
    return sorted(i for i in ips if not i.startswith("127."))


def classify_jpeg(jpeg):
    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError("could not decode the JPEG")
    res = MODEL.predict(img, imgsz=IMGSZ, verbose=False, device=DEVICE)[0]
    probs = res.probs.data.detach().cpu().numpy().astype(float)
    order = np.argsort(probs)[::-1][:3]
    return [{"name": res.names[int(i)], "conf": round(float(probs[i]), 4)} for i in order]


def main():
    global MODEL, DEVICE, IMGSZ
    ap = argparse.ArgumentParser()
    ap.add_argument("--model")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--imgsz", type=int, default=224)
    ap.add_argument("--pin", help="require this PIN on the website to start the robot (Stop never needs it)")
    a = ap.parse_args()

    path = find_model(a.model)
    IMGSZ = a.imgsz
    try:
        import torch
        DEVICE = 0 if torch.cuda.is_available() else "cpu"
    except Exception:
        DEVICE = "cpu"

    print(f"Loading {path} on {'GPU' if DEVICE == 0 else 'CPU'} ...")
    MODEL = YOLO(str(path))
    if MODEL.task != "classify":
        sys.exit(f"{path} is a '{MODEL.task}' model - this server needs a classify model.")
    classify_jpeg(cv2.imencode(".jpg", np.zeros((480, 640, 3), np.uint8))[1].tobytes())   # warm-up
    classes = list(MODEL.names.values())
    print(f"{len(classes)} classes loaded.")

    server, store = dashboard.make_server(
        a.port, classify_jpeg,
        info={"model": str(path), "device": str(DEVICE), "imgsz": IMGSZ, "classes": classes},
        live_prep=leaf_gate.prepare, pin=a.pin)
    print(f"\nDashboard:  http://localhost:{a.port}   ({len(store.scans)} earlier scans loaded)")
    print("On the Pi set ONE of these (whichever address is on the hotspot):")
    for ip in my_ips():
        print(f"    export PMR_LAPTOP_URL=http://{ip}:{a.port}")
    print("If the Pi cannot connect, allow the port in the Windows firewall "
          "(PowerShell as Administrator):\n"
          f'    New-NetFirewallRule -DisplayName "PMR server" -Direction Inbound -Protocol TCP -LocalPort {a.port} -Action Allow')
    print("Ctrl+C to stop.\n")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nbye")


if __name__ == "__main__":
    main()
