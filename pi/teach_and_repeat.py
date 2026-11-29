"""
PMR - Teach & repeat
--------------------------------------------------------------------------
1) TEACH:  you drive the robot to each plant by typing short commands. Every
   command is executed AND recorded. At each plant type "c" to photograph the
   leaf, send it to the laptop and see the class (it also appears on the dashboard).
2) REPEAT: put the robot back on the same start spot, facing the same way, and it
   replays what you did, checking each plant by itself.

On the Pi:
    source ~/lidar_env/bin/activate
    export PMR_LAPTOP_URL=http://<laptop-ip>:8000
    python3 teach_and_repeat.py teach                    # record -> route.json
    python3 teach_and_repeat.py replay                   # replay route.json
    python3 teach_and_repeat.py show                     # print the route only

Optional LiDAR stop (stops a FORWARD move if something is closer than 25 cm ahead):
    python3 teach_and_repeat.py replay --lidar /dev/ttyUSB0 --stop-cm 25

Optional pan/tilt camera (at each plant it sweeps, finds a leaf, centres on it, takes the sharpest shot):
    python3 teach_and_repeat.py replay --pantilt

Live camera view on the website is ON by default (a snapshot per second, classified on the laptop
only when a leaf is in the picture). Turn it off with --no-live.

No servos? Camera-only leaf finder (finds the leaf in the picture, crops to it, takes the sharpest shot):
    python3 teach_and_repeat.py replay --leaf
    python3 teach_and_repeat.py replay --leaf --search-turns 2    # may turn the body +-25 deg to look, then turns back

Teach commands (type, press Enter):
    f 2.5      drive FORWARD for 2.5 seconds        b 1     drive BACKWARD 1 second
    l 90       pivot LEFT 90 degrees (5..180)       r 45    pivot RIGHT 45 degrees
    c          check this plant (photo -> laptop)   c A1    same, with your own label
    hold off   switch heading-hold off (hold on = back on)
    done       save and finish
Ctrl+C stops the robot at any time (and saves the route while teaching).

Notes:
  * Turns come from the MPU (accurate). Forward distance is TIME based; heading-hold
    keeps it straight, but the distance still varies with ground and battery.
    Teach and replay on the same ground, with the same battery level.
  * Stay next to the robot with a hand on the battery disconnect.
"""

import argparse
import csv
import json
import os
import sys
import threading
import time

import cv2
import serial

ESP32_PORT = os.environ.get("PMR_ESP32_PORT", "/dev/ttyUSB1")   # set by: source ~/pmr_ports.sh (python3 find_ports.py)
BAUD = 115200
CAMERA_INDEX = int(os.environ.get("PMR_CAMERA", "0"))
RESEND_S = 0.5                  # firmware watchdog stops the robot after 1.5 s of silence
RESULTS_CSV = "route_results.csv"


# ------------------------------------------------------------------ LiDAR front guard
class FrontGuard:
    """Background LiDAR reader: how far is the nearest thing dead ahead (cm)?"""

    def __init__(self, port, cone_deg=30):
        from rplidar import RPLidar            # only needed when --lidar is used
        self.lidar = RPLidar(port)
        self.cone = cone_deg
        self.front_cm = None
        self.t = 0.0
        self._running = True
        threading.Thread(target=self._worker, daemon=True).start()
        time.sleep(3)                          # motor spin-up + first scan

    def _reset(self):
        try:
            self.lidar.stop()
            self.lidar.stop_motor()
            time.sleep(0.5)
            self.lidar._serial.reset_input_buffer()
        except Exception:
            pass

    def _worker(self):
        self._reset()
        retries = 0
        while self._running and retries < 5:
            try:
                self.lidar.start_motor()
                time.sleep(2)
                for scan in self.lidar.iter_scans():
                    if not self._running:
                        return
                    vals = [d for (_q, a, d) in scan if (a <= self.cone or a >= 360 - self.cone) and d > 0]
                    self.front_cm = min(vals) / 10.0 if vals else None
                    self.t = time.time()
                break
            except Exception as e:
                retries += 1
                print(f"[LiDAR] error ({retries}/5): {e} - resetting")
                self._reset()
                time.sleep(1)

    def front(self, max_age=1.0):
        return self.front_cm if (time.time() - self.t) < max_age else None

    def close(self):
        self._running = False
        self._reset()
        try:
            self.lidar.disconnect()
        except Exception:
            pass


# ------------------------------------------------------------------ robot (ESP32)
class Robot:
    def __init__(self, port, guard=None, stop_cm=25.0):
        self.esp = serial.Serial(port, BAUD, timeout=1)
        self.guard = guard
        self.stop_cm = stop_cm
        self.last_turn = None               # measured angle of the last turn (+ = left)
        time.sleep(2)                       # let the ESP32 finish booting / arming

    def send(self, cmd, wait=3.0):
        try:
            self.esp.reset_input_buffer()
        except Exception:
            pass
        self.esp.write((cmd + "\n").encode())
        deadline = time.time() + wait
        while time.time() < deadline:
            if self.esp.in_waiting:
                line = self.esp.readline().decode(errors="ignore").strip()
                if line.startswith("RECEIVED:"):
                    return True
                if line.startswith(("TURN_RESULT", "TURN TIMEOUT")):
                    print("   " + line)
                    if line.startswith("TURN_RESULT") and "angle=" in line:
                        try:
                            self.last_turn = float(line.split("angle=")[1].split()[0])   # + = left
                        except ValueError:
                            pass
            else:
                time.sleep(0.005)
        print(f"   [WARN] no acknowledgement for '{cmd}'")
        return False

    def stop(self):
        return self.send("STOP", wait=1.5)

    def drive(self, direction, seconds):
        """Returns True if the full time was driven, False if the LiDAR stopped it early."""
        end = time.time() + seconds
        completed = True
        try:
            while time.time() < end:
                if direction == "FORWARD" and self.guard is not None:
                    f = self.guard.front()
                    if f is not None and f < self.stop_cm:
                        print(f"   [LiDAR] obstacle {f:.0f} cm ahead - stopped early")
                        completed = False
                        break
                self.send(direction, wait=0.4)
                time.sleep(max(0.0, min(RESEND_S, end - time.time())))
        finally:
            self.stop()
        return completed

    def turn(self, direction, deg):
        deg = int(round(max(5, min(180, deg))))
        return self.send(f"{direction} {deg}", wait=4 + deg * 0.12)

    def hold(self, on):
        return self.send("HOLD ON" if on else "HOLD OFF", wait=1.5)

    def close(self):
        try:
            self.stop()
        except Exception:
            pass
        self.esp.close()


# ------------------------------------------------------------------ camera + classifier
class Camera:
    def __init__(self, index=CAMERA_INDEX):
        self.cap = cv2.VideoCapture(index)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError("Could not open the camera (is another program using it?)")
        self.lock = threading.Lock()        # the live-view thread and the route share this camera

    def grab(self):
        frame = None
        with self.lock:
            for _ in range(6):              # drop stale buffered frames, let exposure settle
                ok, f = self.cap.read()
                if ok:
                    frame = f
        return frame

    def snap(self):
        """One quick frame for the live view."""
        with self.lock:
            self.cap.read()
            ok, f = self.cap.read()
        return f if ok else None

    def close(self):
        self.cap.release()


def load_classifier():
    try:
        import remote_classifier
        return remote_classifier.build()
    except Exception as e:
        print(f"[WARN] classifier unavailable ({e}) - photos will be saved but not classified")
        return None


FINDER = None                   # a leaf_finder.LeafFinder when --pantilt is used


def check_plant(label, cam, classify):
    try:
        import remote_classifier
        remote_classifier.notify_scanning(label)         # website: "Scanning plant X ..."
    except Exception:
        pass
    stamp = time.strftime("%Y%m%d_%H%M%S")
    img_name = f"plant{label}_{stamp}.jpg"
    if FINDER is not None:                  # sweep the pan/tilt camera, centre on a leaf, take the sharpest shot
        frame, _info = FINDER.find_and_capture(label)
        if frame is None:
            text, img_name = "no leaf found", "(none)"
    else:
        time.sleep(1.0)                     # let the picture settle
        frame = cam.grab()
        if frame is None:
            text, img_name = "ERROR: no camera frame", "(none)"
    if frame is not None:
        cv2.imwrite(img_name, frame)
        if classify is None:
            text = "not classified"
        else:
            try:
                name, conf = classify(frame, plant=label)
                text = f"{name} ({conf:.2f})"
            except Exception as e:
                text = f"ERROR: {e}"
    new = not os.path.exists(RESULTS_CSV)
    with open(RESULTS_CSV, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["time", "plant", "result", "image"])
        w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), label, text, img_name])
    print(f"   PLANT {label}: {text}   [{img_name}]")
    return text


# ------------------------------------------------------------------ route handling
def describe(step):
    t = step["type"]
    if t == "drive":
        return f"{step['dir'].lower()} {step['seconds']} s"
    if t == "turn":
        return f"{step['dir'].lower()} {step['deg']} deg"
    if t == "hold":
        return f"heading-hold {'on' if step['on'] else 'off'}"
    return f"check plant {step['label']}"


def save_route(route, path):
    with open(path, "w") as f:
        json.dump(route, f, indent=2)


HELP = ("commands:  f <sec> | b <sec> | l <deg> | r <deg> | c [label] | hold on/off | done\n"
        "           example: f 2.5  then  r 90  then  f 1.5  then  c")


def teach(robot, cam, classify, route_file):
    route = []
    print(HELP)
    print("Start the robot on its start spot. Everything you type is executed and recorded.\n")
    try:
        while True:
            parts = input("teach> ").strip().lower().split()
            if not parts:
                continue
            c = parts[0]
            try:
                if c in ("f", "b"):
                    secs = float(parts[1])
                    d = "FORWARD" if c == "f" else "BACKWARD"
                    robot.drive(d, secs)
                    route.append({"type": "drive", "dir": d, "seconds": secs})
                elif c in ("l", "r"):
                    deg = float(parts[1])
                    d = "LEFT" if c == "l" else "RIGHT"
                    robot.turn(d, deg)
                    route.append({"type": "turn", "dir": d, "deg": deg})
                elif c == "c":
                    label = parts[1] if len(parts) > 1 else str(sum(s["type"] == "check" for s in route) + 1)
                    check_plant(label, cam, classify)
                    route.append({"type": "check", "label": label})
                elif c == "hold" and len(parts) > 1 and parts[1] in ("on", "off"):
                    on = parts[1] == "on"
                    robot.hold(on)
                    route.append({"type": "hold", "on": on})
                elif c == "done":
                    break
                else:
                    print(HELP)
                    continue
            except (IndexError, ValueError):
                print("   usage: f 2.5 / b 1 / l 90 / r 45 / c / hold off / done")
                continue
            save_route(route, route_file)
    except (KeyboardInterrupt, EOFError):
        print("\nstopping")
        robot.stop()
    save_route(route, route_file)
    print(f"\nSaved {len(route)} steps to {route_file}. Replay with: python3 teach_and_repeat.py replay")


def replay(robot, cam, classify, route):
    print(f"Replaying {len(route)} steps. Ctrl+C stops the robot.\n")
    results = {}
    try:
        for i, s in enumerate(route, 1):
            print(f"[{i}/{len(route)}] {describe(s)}")
            if s["type"] == "drive":
                robot.drive(s["dir"], s["seconds"])
            elif s["type"] == "turn":
                robot.turn(s["dir"], s["deg"])
            elif s["type"] == "hold":
                robot.hold(s["on"])
            else:
                results[s["label"]] = check_plant(s["label"], cam, classify)
            time.sleep(0.4)                 # small pause so the chassis settles between steps
    except KeyboardInterrupt:
        print("\nstopped by user")
        robot.stop()
    print("\n=========== SUMMARY ===========")
    for label, text in results.items():
        print(f"  plant {label}: {text}")
    print(f"Saved to {RESULTS_CSV} and the laptop dashboard")
    print("===============================")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["teach", "replay", "show"])
    ap.add_argument("--route", default="route.json")
    ap.add_argument("--port", default=ESP32_PORT, help="ESP32 serial port")
    ap.add_argument("--lidar", metavar="PORT", nargs="?", const=os.environ.get("PMR_LIDAR_PORT", "/dev/ttyUSB0"),
                    help="enable the LiDAR front obstacle stop (port optional: PMR_LIDAR_PORT is used)")
    ap.add_argument("--stop-cm", type=float, default=25.0)
    ap.add_argument("--pantilt", action="store_true",
                    help="at each plant, sweep the pan/tilt camera to find a leaf and centre on it")
    ap.add_argument("--live", type=float, nargs="?", const=1.0, metavar="SECONDS",
                    help="seconds between camera snapshots for the website Live view (default 1; it is ON by default)")
    ap.add_argument("--no-live", action="store_true", help="do not send the live camera view to the website")
    ap.add_argument("--leaf", action="store_true",
                    help="NO servos: find the leaf in the picture and crop to it before classifying")
    ap.add_argument("--search-turns", type=int, default=0,
                    help="with --leaf: if no leaf is in view, turn the robot body up to N times to look (then turn back)")
    ap.add_argument("--search-deg", type=float, default=25)
    a = ap.parse_args()

    if a.mode == "show":
        with open(a.route) as f:
            for i, s in enumerate(json.load(f), 1):
                print(f"{i:2d}. {describe(s)}")
        return

    route = None
    if a.mode == "replay":
        if not os.path.exists(a.route):
            sys.exit(f"{a.route} not found - run teach first")
        with open(a.route) as f:
            route = json.load(f)

    classify = load_classifier()
    cam = Camera()
    guard = None
    if a.lidar:
        guard = FrontGuard(a.lidar)
        print(f"[LiDAR] front guard on: forward moves stop below {a.stop_cm:.0f} cm")
    robot = Robot(a.port, guard=guard, stop_cm=a.stop_cm)
    live = None
    if not a.no_live:
        import live_sender
        import remote_classifier
        if remote_classifier.LAPTOP_URL:
            live = live_sender.LiveSender(cam.snap, remote_classifier.LAPTOP_URL, a.live or 1.0)
            live.start()
        else:
            print("[LIVE] PMR_LAPTOP_URL is not set - the website live view is off")
    global FINDER
    if a.leaf:
        import leaf_finder
        FINDER = leaf_finder.CameraLeafFinder(robot, cam, search_turns=a.search_turns, turn_deg=a.search_deg)
        print("[LEAF] camera-only leaf finder on: crops to the leaf"
              + (f", body search up to {a.search_turns} turns of {a.search_deg:.0f} deg" if a.search_turns else ""))
    elif a.pantilt:
        import leaf_finder
        FINDER = leaf_finder.LeafFinder(robot, cam)
        robot.send("CENTER", wait=8.0)
        print("[PAN/TILT] leaf finder on: the camera searches for a leaf at every plant")
    try:
        if a.mode == "teach":
            teach(robot, cam, classify, a.route)
        else:
            replay(robot, cam, classify, route)
    finally:
        if live:
            live.stop()
        robot.close()
        cam.close()
        if guard:
            guard.close()


if __name__ == "__main__":
    main()
