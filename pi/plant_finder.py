"""
PMR - Plant finder
--------------------------------------------------------------------------
Patrols with the LiDAR (avoiding obstacles). A printed ArUco marker sits on
each plant pot (IDs 1,2,3). When the camera sees a marker the robot has not
checked yet, it turns toward it, drives up, stops ~30 cm away, runs the leaf
classifier, logs the result, turns away and carries on until every plant
has been checked.

    camera -> bearing to the marker      (no depth camera needed)
    LiDAR  -> how close we really are    (stop distance + obstacle avoidance)
    MPU    -> accurate turns (on the ESP32)
    SLAM   -> builds the map of the place (not used to steer)

Run (inside ~/lidar_env):
    python3 plant_finder.py                       normal run
    python3 plant_finder.py --survey              map the venue (patrol only, saves the map)
    python3 plant_finder.py --load-map map_survey.bin
                                                  start with the surveyed map. Start the robot on the
                                                  SAME marked spot, facing the SAME way, as in the survey.
    python3 plant_finder.py --lidar-test          10-second check of the LiDAR front/left/right sectors
Options: --map-m 4 (map width in metres), --minutes 10 (stop after N minutes),
         --ids 1 2 3 (which plant markers to look for)
Ctrl+C stops the robot safely.
"""

import argparse
import csv
import json
import os
import random
import threading
import time

import cv2
import numpy as np
import serial
from rplidar import RPLidar
from breezyslam.algorithms import RMHC_SLAM
from breezyslam.sensors import Laser

# ------------------------------------------------------------------ settings
LIDAR_PORT = os.environ.get("PMR_LIDAR_PORT", "/dev/ttyUSB0")      # set by: source ~/pmr_ports.sh (python3 find_ports.py)
ESP32_PORT = os.environ.get("PMR_ESP32_PORT", "/dev/ttyUSB1")
BAUD = 115200

EXPECTED_PLANT_IDS = [1, 2, 3]

# LiDAR geometry. RPLIDAR angles run CLOCKWISE from the front (0 deg = front),
# so the robot's RIGHT is ~90 deg and LEFT ~270 deg. If --lidar-test shows the
# opposite on your robot, set this to False.
LIDAR_CLOCKWISE = True
FRONT_CONE_DEG = 30

# Patrol
OBSTACLE_STOP_CM = 40
LOOP_DELAY_S = 0.2
SWEEP_EVERY_N_STEPS = 15
PATROL_TURN_DEG = 90

# Seeing a marker
SEEN_TICKS_REQUIRED = 2        # must see it on 2 consecutive ticks before reacting (ignores flukes)

# Approach
MARKER_STOP_CM = 30            # camera-estimated distance at which we stop
LIDAR_STOP_CM = 25             # LiDAR backup: something this close dead ahead (and the marker is near)
BEARING_TOL_DEG = 8            # aligned well enough to drive straight
TURN_GAIN = 0.8                # turn 80% of the measured bearing (avoids overshoot)
MIN_TURN_DEG, MAX_TURN_DEG = 6, 45
SETTLE_S = 0.5                 # pause after a turn so the picture is steady
LOST_LIMIT = 6                 # ticks without the marker before giving up
APPROACH_MAX_S = 90
TURN_AWAY_DEG = 180            # after a check, turn around and leave

MIN_CONFIDENCE = 0.60          # below this the classifier answer is reported as "uncertain"

# Map
MAP_PIXELS = 500
SCAN_RATE_HZ = 5.5


# ------------------------------------------------------------------ helpers
def scan_to_slam_bins(scan):
    """
    RPLIDAR angles run clockwise from the front; BreezySLAM wants counter-clockwise
    angles with the front at index 180. Without this the map and pose come out
    mirrored (verified in simulation).
    """
    distances = [0] * 360
    for _quality, angle, distance in scan:
        distances[int(round(180 - angle)) % 360] = int(distance)
    return distances


def sector_min_cm(scan, lo, hi):
    vals = [d for (_q, a, d) in scan if lo <= a <= hi and d > 0]
    return min(vals) / 10.0 if vals else None


def front_min_cm(scan, cone=FRONT_CONE_DEG):
    vals = [d for (_q, a, d) in scan if (a <= cone or a >= 360 - cone) and d > 0]
    return min(vals) / 10.0 if vals else None


def left_right_min_cm(scan):
    s60_120 = sector_min_cm(scan, 60, 120)
    s240_300 = sector_min_cm(scan, 240, 300)
    return (s240_300, s60_120) if LIDAR_CLOCKWISE else (s60_120, s240_300)   # (left, right)


def load_classifier():
    """Laptop (GPU model + dashboard) first; local NCNN model as automatic backup.
    Set PMR_LAPTOP_URL=http://<laptop-ip>:8000 before running."""
    try:
        import remote_classifier
        return remote_classifier.build()
    except Exception as e:
        print(f"[WARN] classifier unavailable ({e}). Plants will be visited but not classified.")
        return None


# ------------------------------------------------------------------ controller
class RobotController:
    def __init__(self, esp, lidar, slam, vision, classify_fn, map_px, map_m,
                 expected_ids, survey=False, out_dir="."):
        self.esp, self.lidar, self.slam, self.vision = esp, lidar, slam, vision
        self.classify = classify_fn
        self.map_px, self.map_m = map_px, map_m
        self.survey = survey
        self.out_dir = out_dir
        self.mapbytes = bytearray(map_px * map_px)

        self._lock = threading.Lock()
        self._front = self._left = self._right = None
        self._pose = (0.0, 0.0, 0.0)
        self._scan_count = 0
        self._running = True

        self.mode = "PATROL"
        self.pending_ids = set(expected_ids)
        self.results = {}              # id -> result text
        self.cooldown = {}             # id -> time before which we won't approach it again
        self.seen = {}                 # id -> {"first_seen":..., "min_distance_cm":...}
        self._streak = {}
        self.target_id = None
        self._lost = 0
        self._approach_started = 0.0
        self._patrol_steps = 0

    # ---------------- serial ----------------
    def send_cmd(self, cmd, timeout=3.0):
        """Send one command and wait for the ESP32's 'RECEIVED:' acknowledgement."""
        try:
            self.esp.reset_input_buffer()
        except Exception:
            pass
        self.esp.write((cmd + "\n").encode())
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.esp.in_waiting:
                line = self.esp.readline().decode(errors="ignore").strip()
                if not line:
                    continue
                if line.startswith("RECEIVED:"):
                    return True
                print(f"  ESP32: {line}")        # TURN_RESULT, WATCHDOG, timeouts...
            else:
                time.sleep(0.005)
        print(f"  [WARN] no acknowledgement for '{cmd}'")
        return False

    def stop(self):
        return self.send_cmd("STOP")

    def turn(self, direction, deg):
        deg = int(round(max(5, min(180, deg))))
        return self.send_cmd(f"{direction} {deg}", timeout=4 + deg * 0.12)

    # ---------------- LiDAR + SLAM thread ----------------
    def _lidar_worker(self):
        try:
            self.lidar.stop()
            self.lidar.stop_motor()
            time.sleep(0.5)
            self.lidar._serial.reset_input_buffer()
        except Exception:
            pass
        retries = 0
        while self._running and retries < 5:
            try:
                self.lidar.start_motor()
                time.sleep(2)
                for scan in self.lidar.iter_scans():
                    if not self._running:
                        return
                    front = front_min_cm(scan)
                    left, right = left_right_min_cm(scan)
                    # No odometry hint: SLAM tracks rotation and motion from the scans alone
                    # (verified in simulation to track within ~1 degree).
                    self.slam.update(scan_to_slam_bins(scan), pose_change=None)
                    pose = self.slam.getpos()
                    with self._lock:
                        self._front, self._left, self._right = front, left, right
                        self._pose = pose
                        self._scan_count += 1
                        n = self._scan_count
                    if n % 40 == 0:
                        self.save_map(os.path.join(self.out_dir, "map_live.png"))
                break
            except Exception as e:
                retries += 1
                print(f"[LiDAR] error ({retries}/5): {e} - resetting and retrying")
                try:
                    self.lidar.stop()
                    self.lidar.stop_motor()
                    time.sleep(0.5)
                    self.lidar._serial.reset_input_buffer()
                except Exception:
                    pass
                time.sleep(1)
        if retries >= 5:
            print("[LiDAR] could not recover - check the cable and power.")

    def _state(self):
        with self._lock:
            return self._front, self._left, self._right, self._pose

    # ---------------- map ----------------
    def save_map(self, path):
        try:
            self.slam.getmap(self.mapbytes)
            img = np.frombuffer(bytes(self.mapbytes), dtype=np.uint8).reshape(self.map_px, self.map_px)
            cv2.imwrite(path, img)
        except Exception as e:
            print(f"[MAP] could not save {path}: {e}")

    def save_survey(self):
        self.save_map(os.path.join(self.out_dir, "map_survey.png"))
        with open(os.path.join(self.out_dir, "map_survey.bin"), "wb") as f:
            f.write(bytes(self.mapbytes))
        with open(os.path.join(self.out_dir, "map_survey.json"), "w") as f:
            json.dump({"map_px": self.map_px, "map_m": self.map_m, "plants_seen": self.seen}, f, indent=2)
        print("[SURVEY] saved map_survey.png / .bin / .json")

    # ---------------- plants ----------------
    def _note_seen(self):
        now = time.time()
        for mid, det in self.vision.get_detections().items():
            rec = self.seen.setdefault(mid, {"first_seen": now, "min_distance_cm": det.distance_cm})
            rec["min_distance_cm"] = min(rec["min_distance_cm"], round(det.distance_cm, 1))

    def _pick_target(self):
        now = time.time()
        dets = self.vision.get_detections()
        cands = [d for i, d in dets.items() if i in self.pending_ids and now >= self.cooldown.get(i, 0)]
        self._streak = {i: n for i, n in self._streak.items() if i in {d.id for d in cands}}
        if not cands:
            return None
        best = min(cands, key=lambda d: d.distance_cm)
        self._streak[best.id] = self._streak.get(best.id, 0) + 1
        return best.id if self._streak[best.id] >= SEEN_TICKS_REQUIRED else None

    def _begin_approach(self, marker_id):
        print(f"[PLANT {marker_id}] marker spotted - approaching")
        self.mode = "APPROACH"
        self.target_id = marker_id
        self._lost = 0
        self._approach_started = time.time()
        self._streak = {}

    def _end_approach(self, cooldown=0.0):
        if cooldown and self.target_id is not None:
            self.cooldown[self.target_id] = time.time() + cooldown
        self.mode = "PATROL"
        self.target_id = None

    def check_plant(self, plant_id, frame):
        """Classify what the camera sees and log it. Returns a short result string."""
        stamp = time.strftime("%Y%m%d_%H%M%S")
        img_name = f"plant{plant_id}_{stamp}.jpg"
        if frame is not None:
            try:
                cv2.imwrite(os.path.join(self.out_dir, img_name), frame)
            except Exception as e:
                print(f"[WARN] could not save {img_name}: {e}")
                img_name = "(not saved)"
        if frame is None:
            text = "ERROR: no camera frame"
        elif self.classify is None:
            text = "not classified (classifier unavailable)"
        else:
            try:
                name, conf = self.classify(frame, plant=plant_id)
                text = f"uncertain ({name} {conf:.2f})" if conf < MIN_CONFIDENCE else f"{name} ({conf:.2f})"
            except Exception as e:
                text = f"ERROR: {e}"
        try:
            path = os.path.join(self.out_dir, "plant_results.csv")
            new = not os.path.exists(path)
            with open(path, "a", newline="") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["time", "plant_id", "result", "image"])
                w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), plant_id, text, img_name])
        except Exception as e:
            print(f"[WARN] could not write plant_results.csv: {e}")
        return text

    def _arrive(self):
        pid = self.target_id
        self.stop()
        time.sleep(1.0)                                  # let the picture settle
        visible = pid in self.vision.get_detections(max_age=1.5)
        if not visible:
            print(f"[PLANT {pid}] marker no longer visible at the stop point - skipping, will retry later")
            self._end_approach(cooldown=20)
        else:
            text = self.check_plant(pid, self.vision.get_frame())
            self.results[pid] = text
            self.pending_ids.discard(pid)
            print(f"[PLANT {pid}] CHECKED -> {text}")
            self._end_approach()
        self.turn(random.choice(["LEFT", "RIGHT"]), TURN_AWAY_DEG)   # leave the pot behind us

    # ---------------- behaviours ----------------
    def _choose_turn_direction(self, left_cm, right_cm):
        if left_cm is None or right_cm is None or abs(left_cm - right_cm) < 15:
            return random.choice(["LEFT", "RIGHT"])
        return "LEFT" if left_cm > right_cm else "RIGHT"

    def _patrol_step(self, front, left, right):
        self._patrol_steps += 1
        if front is not None and front < OBSTACLE_STOP_CM:
            d = self._choose_turn_direction(left, right)
            print(f"[PATROL] obstacle at {front:.0f} cm - turning {d} (L={left}, R={right})")
            self.stop()
            self.turn(d, PATROL_TURN_DEG)
        elif self._patrol_steps % SWEEP_EVERY_N_STEPS == 0:
            d = self._choose_turn_direction(left, right)
            print(f"[PATROL] sweep turn {d}")
            self.stop()
            self.turn(d, PATROL_TURN_DEG)
        else:
            self.send_cmd("FORWARD")

    def _approach_step(self, front):
        pid = self.target_id
        if time.time() - self._approach_started > APPROACH_MAX_S:
            print(f"[PLANT {pid}] taking too long - giving up for now")
            self.stop()
            self._end_approach(cooldown=30)
            return

        det = self.vision.get_detections().get(pid)
        if det is None:
            self._lost += 1
            self.stop()                                   # stand still while we look for it again
            if self._lost >= LOST_LIMIT:
                print(f"[PLANT {pid}] lost sight of the marker - back to patrol")
                self._end_approach(cooldown=8)
            return
        self._lost = 0

        close_by_camera = det.distance_cm <= MARKER_STOP_CM
        close_by_lidar = (front is not None and front <= LIDAR_STOP_CM
                          and det.distance_cm < 80 and abs(det.bearing_deg) <= 20)
        if close_by_camera or close_by_lidar:
            self._arrive()
            return

        if front is not None and front <= LIDAR_STOP_CM and det.distance_cm >= 80:
            print(f"[PLANT {pid}] something is in the way ({front:.0f} cm) - giving up this approach for now")
            self.stop()
            self._end_approach(cooldown=15)
            return

        if abs(det.bearing_deg) > BEARING_TOL_DEG:
            deg = min(MAX_TURN_DEG, max(MIN_TURN_DEG, abs(det.bearing_deg) * TURN_GAIN))
            self.stop()
            self.turn("RIGHT" if det.bearing_deg > 0 else "LEFT", deg)
            time.sleep(SETTLE_S)
            return

        self.send_cmd("FORWARD")

    # ---------------- main loop ----------------
    def run(self, minutes=None):
        threading.Thread(target=self._lidar_worker, daemon=True).start()
        print("Waiting for LiDAR data...")
        t0 = time.time()
        while self._state()[0] is None and self._running and time.time() - t0 < 40:
            time.sleep(0.1)
        if self._state()[0] is None:
            print("No LiDAR data after 40 s - check the LiDAR cable/port. Stopping.")
            self.shutdown()
            return
        label = "SURVEY (patrol + map only)" if self.survey else f"looking for plants {sorted(self.pending_ids)}"
        print(f"Ready - {label}. Ctrl+C to stop.\n")
        end = time.time() + minutes * 60 if minutes else None
        try:
            while self._running:
                if end and time.time() > end:
                    print("Time limit reached.")
                    break
                if not self.survey and not self.pending_ids:
                    print("All plants checked!")
                    break
                front, left, right, _pose = self._state()
                self._note_seen()
                if self.mode == "PATROL":
                    tid = None if self.survey else self._pick_target()
                    if tid is not None:
                        self._begin_approach(tid)
                    else:
                        self._patrol_step(front, left, right)
                else:
                    self._approach_step(front)
                time.sleep(LOOP_DELAY_S)
        except KeyboardInterrupt:
            print("\nStopping...")
        finally:
            self.shutdown()

    def shutdown(self):
        self._running = False
        try:
            self.stop()
        except Exception:
            pass
        if self.survey:
            self.save_survey()
        else:
            self.save_map(os.path.join(self.out_dir, "map_run.png"))
        try:
            self.vision.stop()
        except Exception:
            pass
        try:
            self.lidar.stop()
            self.lidar.stop_motor()
            self.lidar.disconnect()
        except Exception:
            pass
        try:
            self.esp.close()
        except Exception:
            pass
        self.print_summary()

    def print_summary(self):
        print("\n=========== SUMMARY ===========")
        if self.survey:
            print("Plant markers seen during survey:", sorted(self.seen) or "none")
        else:
            for pid in sorted(set(self.results) | self.pending_ids):
                print(f"  plant {pid}: {self.results.get(pid, 'NOT CHECKED')}")
            print("Results also saved to plant_results.csv")
        print("===============================")


# ------------------------------------------------------------------ entry points
def lidar_side_test(port, seconds=10):
    """Prints front/left/right clearance so you can confirm which side is which."""
    lidar = RPLidar(port)
    try:
        lidar.start_motor()
        time.sleep(2)
        print("Put your hand ~20 cm from the LiDAR, first FRONT, then on the robot's LEFT, then RIGHT.")
        end = time.time() + seconds
        for scan in lidar.iter_scans():
            f = front_min_cm(scan)
            l, r = left_right_min_cm(scan)
            fmt = lambda v: "  -- " if v is None else f"{v:5.0f}"
            print(f"FRONT {fmt(f)} cm | LEFT {fmt(l)} cm | RIGHT {fmt(r)} cm")
            if time.time() > end:
                break
    finally:
        lidar.stop()
        lidar.stop_motor()
        lidar.disconnect()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--survey", action="store_true")
    ap.add_argument("--load-map", metavar="FILE")
    ap.add_argument("--map-m", type=float, default=4.0)
    ap.add_argument("--minutes", type=float)
    ap.add_argument("--ids", type=int, nargs="+", default=EXPECTED_PLANT_IDS)
    ap.add_argument("--lidar-test", action="store_true")
    args = ap.parse_args()

    if args.lidar_test:
        lidar_side_test(LIDAR_PORT)
        return

    map_m = args.map_m
    saved_map = None
    if args.load_map:
        with open(args.load_map, "rb") as f:
            saved_map = bytearray(f.read())
        sidecar = os.path.splitext(args.load_map)[0] + ".json"
        if os.path.exists(sidecar):
            with open(sidecar) as f:
                meta = json.load(f)
            map_m = meta.get("map_m", map_m)
        if len(saved_map) != MAP_PIXELS * MAP_PIXELS:
            raise SystemExit(f"{args.load_map} is not a {MAP_PIXELS}x{MAP_PIXELS} map")

    from marker_vision import MarkerVision
    laser = Laser(360, SCAN_RATE_HZ, 360, 6000, 0, 0)
    slam = RMHC_SLAM(laser, MAP_PIXELS, map_m)
    if saved_map is not None:
        slam.setmap(saved_map)
        print(f"[MAP] loaded {args.load_map} ({map_m} m). Robot must start where the survey started.")

    classifier = None if args.survey else load_classifier()
    vision = MarkerVision()
    esp = serial.Serial(ESP32_PORT, BAUD, timeout=1)
    time.sleep(2)
    lidar = RPLidar(LIDAR_PORT)

    controller = RobotController(esp, lidar, slam, vision, classifier, MAP_PIXELS, map_m,
                                 args.ids, survey=args.survey)
    controller.run(minutes=args.minutes)


if __name__ == "__main__":
    main()
