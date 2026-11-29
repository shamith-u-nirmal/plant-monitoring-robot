"""
PMR - Dashboard server (standard library only)
--------------------------------------------------------------------------
Serves, on one port:
    GET  /               the dashboard page (dashboard.html)
    GET  /api/scans      every scan, newest first (JSON)
    GET  /img/<file>     a saved leaf photo
    GET  /health         model info (the Pi uses this to check the link)
    POST /classify       body = JPEG, header X-Plant = plant label -> class + confidence (saved as a scan)
    POST /live           body = JPEG snapshot from the Pi (~1 per second), classified for the live view only
    GET  /live.jpg       the latest snapshot      GET /api/live   its age and live prediction
    POST /api/event      {"scanning": "2"} from the Pi: shows "Scanning plant 2" on the website
    /api/robot, /api/robot/agent, /api/robot/cmd   website buttons <-> Pi agent (queue; Pi polls)
    /api/irrigation, /api/irrigation/node, /api/irrigation/cmd   smart irrigation ESP32 <-> website (ESP32 polls)

Every scan is saved to data/scans.jsonl and the photo to data/images/, so the
dashboard survives restarts. laptop_server.py plugs the real model in.
"""

import json
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import robot_commands

HERE = Path(__file__).resolve().parent
UNCERTAIN_BELOW = 0.60          # confidence under this is shown as "uncertain"


def parse_label(raw):
    """'Augmented Eggplant Leaf Spot Disease' -> ('Eggplant', 'Leaf spot disease', False)"""
    s = raw.replace("Augmented", " ").replace("_", " ")
    low = s.lower()
    crop = "Unknown"
    for key, name in (("eggplant", "Eggplant"), ("tomato", "Tomato"), ("chilli", "Chilli"), ("chili", "Chilli")):
        if key in low:
            crop = name
            break
    clean = re.sub(r"eggplant|tomato|chilli|chili", " ", s, flags=re.I)
    clean = re.sub(r"\s+", " ", clean).strip().lower()
    clean = (clean[:1].upper() + clean[1:]) if clean else raw
    return crop, clean, ("healthy" in low)


def status_for(raw, conf):
    if conf < UNCERTAIN_BELOW:
        return "uncertain"
    return "healthy" if parse_label(raw)[2] else "diseased"


def clean_plant(value):
    value = re.sub(r"[^A-Za-z0-9_-]", "", value or "")[:20]
    return value or "unlabelled"


class ScanStore:
    def __init__(self, data_dir):
        self.dir = Path(data_dir)
        self.img_dir = self.dir / "images"
        self.img_dir.mkdir(parents=True, exist_ok=True)
        self.path = self.dir / "scans.jsonl"
        self.lock = threading.Lock()
        self.scans = []
        if self.path.exists():
            for line in self.path.read_text(encoding="utf-8").splitlines():
                try:
                    self.scans.append(json.loads(line))
                except ValueError:
                    pass

    def add(self, jpeg, plant, top3, ms, source):
        now = time.time()
        stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
        with self.lock:
            n = len(self.scans) + 1
            image = f"{stamp}_{n}_{plant}.jpg"
            (self.img_dir / image).write_bytes(jpeg)
            raw, conf = top3[0]["name"], top3[0]["conf"]
            crop, name, _healthy = parse_label(raw)
            rec = {"id": n, "ts": now, "plant": plant, "crop": crop, "raw": raw, "name": name,
                   "conf": conf, "status": status_for(raw, conf), "image": image, "ms": ms,
                   "top3": [{"name": parse_label(t["name"])[1], "crop": parse_label(t["name"])[0],
                             "conf": t["conf"]} for t in top3],
                   "source": source}
            self.scans.append(rec)
            with open(self.path, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec) + "\n")
        return rec

    def newest_first(self, limit=500):
        with self.lock:
            return list(reversed(self.scans[-limit:]))


def parse_kv(text):
    """'soil=41&temp=28.5&state=idle' -> {'soil': 41, 'temp': 28.5, 'state': 'idle'}"""
    out = {}
    for part in text.strip().split("&"):
        k, _, v = part.partition("=")
        if not k:
            continue
        try:
            f = float(v)
            out[k] = int(f) if f == int(f) else f
        except ValueError:
            out[k] = v
    return out


def validate_irrigation(cmd, ml):
    if cmd in ("stop", "auto_on", "auto_off"):
        return {}
    if cmd == "water":
        try:
            ml = int(float(ml))
        except (TypeError, ValueError):
            raise ValueError("amount must be a number of millilitres")
        if not 50 <= ml <= 2000:
            raise ValueError("amount must be between 50 and 2000 mL")
        return {"ml": ml}
    raise ValueError("unknown irrigation command")


def make_server(port, classify_fn, data_dir=None, info=None, live_prep=None, pin=None):
    """classify_fn(jpeg_bytes) -> [{"name":..., "conf":...}, ...] best first (raises ValueError on a bad image).
    live_prep(jpeg) -> (crop_jpeg, box) or (None, None): the live view only classifies when a leaf is in the picture.
    pin: if set, the website must send it to START anything (Stop never needs it)."""
    store = ScanStore(data_dir or HERE / "data")
    info = info or {}
    page = (HERE / "dashboard.html").read_bytes()
    infer_lock = threading.Lock()
    live = {"jpeg": None, "ts": 0.0, "result": None}      # latest camera snapshot from the Pi (kept in memory only)
    scanning = {"plant": None, "ts": 0.0}                 # "the robot is scanning plant X right now"
    robot = {"ts": 0.0, "ip": None, "status": {}, "log": [], "queue": []}   # the Pi agent (website buttons)
    irr = {"ts": 0.0, "ip": None, "data": {}, "queue": None, "events": [], "next_id": 1}   # smart irrigation node

    class Handler(BaseHTTPRequestHandler):
        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code, obj):
            self._send(code, json.dumps(obj).encode(), "application/json")

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in ("/", "/index.html"):
                return self._send(200, page, "text/html; charset=utf-8")
            if path == "/api/scans":
                return self._json(200, store.newest_first())
            if path.startswith("/img/"):
                f = store.img_dir / Path(path[5:]).name          # basename only: no path tricks
                if f.is_file():
                    return self._send(200, f.read_bytes(), "image/jpeg")
                return self._json(404, {"error": "no such image"})
            if path == "/live.jpg":
                if live["jpeg"]:
                    return self._send(200, live["jpeg"], "image/jpeg")
                return self._json(404, {"error": "no camera frame yet"})
            if path == "/api/live":
                age = round(time.time() - live["ts"], 1) if live["ts"] else None
                last_scan = store.scans[-1]["ts"] if store.scans else 0
                now = time.time()
                busy = (scanning["plant"] if (scanning["plant"] and now - scanning["ts"] < 45 and scanning["ts"] > last_scan) else None)
                return self._json(200, {"ts": live["ts"], "age": age, "result": live["result"], "scanning": busy})
            if path == "/api/irrigation":
                age = round(time.time() - irr["ts"], 1) if irr["ts"] else None
                return self._json(200, {"online": age is not None and age < 8, "age": age, "data": irr["data"],
                                        "events": irr["events"][-15:], "pin_required": bool(pin)})
            if path == "/api/robot":
                age = round(time.time() - robot["ts"], 1) if robot["ts"] else None
                return self._json(200, {"online": age is not None and age < 6, "age": age, "status": robot["status"],
                                        "log": robot["log"][-40:], "pin_required": bool(pin)})
            if path.startswith("/health"):
                return self._json(200, dict(ok=True, scans=len(store.scans), **info))
            return self._json(404, {"error": "not found"})

        def _post_live(self):
            """The Pi sends a snapshot about once a second. Show it; classify it if the model is free
            (scans from /classify always get priority, a busy model just skips this frame's result)."""
            n = int(self.headers.get("Content-Length", 0))
            jpeg = self.rfile.read(n)
            result = live["result"]
            if "classify=0" not in self.path and infer_lock.acquire(blocking=False):
                try:
                    t0 = time.time()
                    crop_jpeg, box = live_prep(jpeg) if live_prep else (jpeg, None)
                    if crop_jpeg is None:
                        result = {"status": "noleaf"}                      # nothing leaf-like in the picture
                    else:
                        top3 = classify_fn(crop_jpeg)
                        raw, conf = top3[0]["name"], top3[0]["conf"]
                        crop, name, _h = parse_label(raw)
                        result = {"crop": crop, "name": name, "conf": conf, "status": status_for(raw, conf),
                                  "ms": int((time.time() - t0) * 1000), "box": box,
                                  "top3": [{"crop": parse_label(t["name"])[0], "name": parse_label(t["name"])[1],
                                            "conf": t["conf"]} for t in top3]}
                finally:
                    infer_lock.release()
            live.update(jpeg=jpeg, ts=time.time(), result=result)
            self._json(200, {"ok": True})

        def _read_json(self):
            n = int(self.headers.get("Content-Length", 0))
            try:
                return json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                return {}

        def _post_robot(self):
            """/api/robot/agent: the Pi agent reports in and collects queued commands.
            /api/robot/cmd:   the website queues a (checked) command."""
            body = self._read_json()
            if self.path.startswith("/api/robot/agent"):
                robot.update(ts=time.time(), ip=self.client_address[0], status=body.get("status", {}),
                             log=body.get("log", [])[-60:])
                cmds, robot["queue"] = robot["queue"], []
                return self._json(200, {"commands": cmds})
            cmd = str(body.get("cmd", ""))
            if pin and cmd != "stop" and str(body.get("pin", "")) != str(pin):
                return self._json(403, {"error": "wrong or missing PIN"})
            if not (robot["ts"] and time.time() - robot["ts"] < 6):
                return self._json(409, {"error": "the robot agent is not connected (run python3 pi_agent.py on the Pi)"})
            try:
                args = robot_commands.validate(cmd, body.get("args"))
            except ValueError as e:
                return self._json(400, {"error": str(e)})
            item = {"cmd": cmd, "args": args}
            if cmd == "stop":
                robot["queue"].insert(0, item)
            else:
                robot["queue"].append(item)
            print(f"[robot] queued {cmd} {args}")
            self._json(200, {"ok": True})

        def _post_irrigation(self):
            """/api/irrigation/node: the ESP32 sends its readings (plain text key=value) and gets a waiting command back.
            /api/irrigation/cmd:  the website queues a command (water N mL / stop / auto on / auto off)."""
            if self.path.startswith("/api/irrigation/node"):
                n = int(self.headers.get("Content-Length", 0))
                data = parse_kv(self.rfile.read(n).decode("utf-8", "ignore"))
                evt = data.pop("evt", None)
                if evt:
                    irr["events"].append({"ts": time.time(), "text": str(evt).replace("_", " ")})
                    print(f"[irrigation] {evt}")
                irr.update(ts=time.time(), ip=self.client_address[0], data=data)
                item, irr["queue"] = irr["queue"], None
                text = "cmd=none" if not item else "cmd=%s&ml=%s&id=%s" % (item["cmd"], item.get("ml", 0), item["id"])
                return self._send(200, text.encode(), "text/plain")
            body = self._read_json()
            cmd = str(body.get("cmd", ""))
            if pin and cmd != "stop" and str(body.get("pin", "")) != str(pin):
                return self._json(403, {"error": "wrong or missing PIN"})
            if not (irr["ts"] and time.time() - irr["ts"] < 8):
                return self._json(409, {"error": "the irrigation node is not connected (check its Wi-Fi and server address)"})
            try:
                extra = validate_irrigation(cmd, body.get("ml"))
            except ValueError as e:
                return self._json(400, {"error": str(e)})
            irr["queue"] = dict(cmd=cmd, id=irr["next_id"], **extra)      # one pending command; the newest wins
            irr["next_id"] += 1
            print(f"[irrigation] queued {cmd} {extra}")
            self._json(200, {"ok": True})

        def do_POST(self):
            if self.path.startswith("/api/irrigation/"):
                return self._post_irrigation()
            if self.path.startswith("/api/robot/"):
                return self._post_robot()
            if self.path.startswith("/api/event"):
                body = self._read_json()
                if body.get("scanning") is not None:
                    scanning.update(plant=clean_plant(str(body["scanning"])), ts=time.time())
                return self._json(200, {"ok": True})
            if self.path.startswith("/live"):
                try:
                    return self._post_live()
                except ValueError as e:
                    return self._json(400, {"error": str(e)})
                except Exception as e:
                    print(f"[live ERROR] {e}")
                    return self._json(500, {"error": str(e)})
            if not self.path.startswith("/classify"):
                return self._json(404, {"error": "use POST /classify or POST /live"})
            try:
                n = int(self.headers.get("Content-Length", 0))
                jpeg = self.rfile.read(n)
                plant = clean_plant(self.headers.get("X-Plant"))
                t0 = time.time()
                with infer_lock:
                    top3 = classify_fn(jpeg)
                ms = int((time.time() - t0) * 1000)
                rec = store.add(jpeg, plant, top3, ms, self.client_address[0])
                print(f"[scan {rec['id']}] plant {plant}: {rec['crop']} / {rec['name']} "
                      f"{rec['conf']:.2f} -> {rec['status']}  ({ms} ms)")
                self._json(200, {"top1": rec["raw"], "conf": rec["conf"], "top3": top3, "ms": ms,
                                 "crop": rec["crop"], "status": rec["status"], "plant": plant})
            except ValueError as e:
                self._json(400, {"error": str(e)})
            except Exception as e:
                print(f"[ERROR] {e}")
                self._json(500, {"error": str(e)})

        def log_message(self, *_):
            pass

    return ThreadingHTTPServer(("0.0.0.0", port), Handler), store
