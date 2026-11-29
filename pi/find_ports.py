"""
PMR - USB port finder
--------------------------------------------------------------------------
The LiDAR, the ESP32 and the camera get different names (/dev/ttyUSB0, ttyUSB1,
video0 ...) depending on plug order and reboots. This script asks each device
who it is, then saves the answer so every other script uses the right ones.

Run it after plugging everything in (about 15 seconds):
    cd ~/pi3/pi
    source ~/lidar_env/bin/activate
    python3 find_ports.py --laptop http://<laptop-ip>:8000
    source ~/pmr_ports.sh                # do this in EVERY new terminal

Run it again whenever you re-plug a cable or reboot the Pi.
Tip: always use the same USB socket for the same device.
"""

import argparse
import glob
import os
import sys
import time

import serial

OUT_FILE = os.path.expanduser("~/pmr_ports.sh")


def serial_candidates():
    return sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))


def probe_lidar(port):
    """True / False, or None if the rplidar library is not installed."""
    try:
        from rplidar import RPLidar
    except ImportError:
        return None
    lidar = None
    try:
        lidar = RPLidar(port, baudrate=115200, timeout=2)
        lidar.get_info()
        return True
    except Exception:
        return False
    finally:
        if lidar is not None:
            try:
                lidar.stop()
                lidar.stop_motor()
                lidar.disconnect()
            except Exception:
                pass


def probe_esp32(port, wait=12.0):
    """The PMR firmware prints 'ESP32 READY' when it boots and answers STATUS."""
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0.3
    try:
        s.dtr = False                       # try not to reset the board while checking
        s.rts = False
    except Exception:
        pass
    try:
        s.open()
    except Exception:
        return False
    try:
        start = time.time()
        buf = b""
        last_poke = 0.0
        while time.time() - start < wait:
            buf += s.read(256)
            if any(k in buf for k in (b"ESP32 READY", b"MPU init", b"STATUS yaw", b"RECEIVED")):
                return True
            if time.time() - last_poke > 2.5:
                try:
                    s.write(b"STATUS\n")
                except Exception:
                    pass
                last_poke = time.time()
        return False
    finally:
        s.close()


def find_camera(max_index=4):
    import cv2
    working = []
    for i in range(max_index):
        cap = cv2.VideoCapture(i)
        try:
            if cap.isOpened():
                ok, _ = cap.read()
                if ok:
                    working.append(i)
        finally:
            cap.release()
    return working


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--laptop", help="laptop dashboard address, e.g. http://10.243.61.231:8000 (saved too)")
    a = ap.parse_args()

    ports = serial_candidates()
    print("USB serial devices found:", ports or "none")
    by_id = "/dev/serial/by-id"
    if os.path.isdir(by_id):
        for name in sorted(os.listdir(by_id)):
            print(f"   {name} -> {os.path.realpath(os.path.join(by_id, name))}")
    if not ports:
        sys.exit("\nNothing found. Check the USB cables (data cables, not charge-only) and that the ESP32 has power.")

    lidar_port, esp_port = None, None
    lidar_known = True
    for p in ports:
        print(f"checking {p} for the LiDAR ...", end=" ", flush=True)
        r = probe_lidar(p)
        if r is None:
            lidar_known = False
            print("skipped (rplidar library not installed in this environment)")
            break
        print("YES" if r else "no")
        if r and lidar_port is None:
            lidar_port = p
    for p in ports:
        if p == lidar_port:
            continue
        print(f"checking {p} for the ESP32 (up to 12 s) ...", end=" ", flush=True)
        ok = probe_esp32(p)
        print("YES" if ok else "no")
        if ok and esp_port is None:
            esp_port = p
            break

    print("checking the camera ...", end=" ", flush=True)
    cams = find_camera()
    cam = cams[0] if cams else None
    print(f"working index(es): {cams}" if cams else "none found")

    lines = []
    if esp_port:
        lines.append(f"export PMR_ESP32_PORT={esp_port}")
    if lidar_port:
        lines.append(f"export PMR_LIDAR_PORT={lidar_port}")
    if cam is not None:
        lines.append(f"export PMR_CAMERA={cam}")
    if a.laptop:
        lines.append(f"export PMR_LAPTOP_URL={a.laptop.rstrip('/')}")
    with open(OUT_FILE, "w") as f:
        f.write("\n".join(lines) + "\n")

    print("\n================ RESULT ================")
    print(f"ESP32  : {esp_port or 'NOT FOUND (is the ESP32 powered? re-flash? try again)'}")
    print(f"LiDAR  : {lidar_port or ('NOT FOUND' if lidar_known else 'not checked')}  (optional: only needed for the obstacle stop)")
    print(f"Camera : {('index ' + str(cam)) if cam is not None else 'NOT FOUND'}")
    print("========================================")
    print(f"Saved to {OUT_FILE}. Now run:   source ~/pmr_ports.sh")
    if not a.laptop:
        print("(add --laptop http://<laptop-ip>:8000 next time to save the laptop address too)")


if __name__ == "__main__":
    main()
