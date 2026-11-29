"""
PMR - Pi agent (website buttons -> robot)
--------------------------------------------------------------------------
Run this on the Pi and leave it running. It connects OUT to the laptop (once a second),
collects the commands queued by the website buttons, and runs the matching PMR script:

    start_replay   python3 teach_and_repeat.py replay --live [--leaf] [--lidar] [--search-turns N]
    teach_start    python3 teach_and_repeat.py teach  --live [--leaf] [--lidar]   (then teach_cmd lines)
    make_route     python3 make_row_route.py ... then teach_and_repeat.py show
    preview_start  python3 live_sender.py            (camera preview only)
    stop           Ctrl+C to the running script (it stops the motors), then force-stop if needed

Only these commands, with checked arguments (robot_commands.py), can be started - the website
cannot run anything else on the Pi. One job at a time.

Start it like this (same terminal setup as everything else):
    cd ~/pi3/pi
    source ~/lidar_env/bin/activate
    source ~/pmr_ports.sh                # ports + PMR_LAPTOP_URL from find_ports.py
    python3 pi_agent.py

Ctrl+C stops the agent (and the current job).
"""

import collections
import json
import os
import signal
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

import robot_commands

HERE = Path(__file__).resolve().parent
LAPTOP = os.environ.get("PMR_LAPTOP_URL", "").rstrip("/")
LOG = collections.deque(maxlen=300)
job = None
lock = threading.Lock()


def log(msg):
    LOG.append(time.strftime("%H:%M:%S ") + str(msg))
    print(msg, flush=True)


class Job:
    def __init__(self, name, argv, teach=False):
        self.name, self.teach = name, teach
        self.proc = subprocess.Popen(argv, cwd=HERE, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True, bufsize=1,
                                     env=dict(os.environ, PYTHONUNBUFFERED="1"))
        self.started = time.time()
        threading.Thread(target=self._read, daemon=True).start()
        log(f"[agent] started {name}: {' '.join(argv[1:])}")

    def _read(self):
        for line in self.proc.stdout:
            line = line.rstrip()
            if line:
                LOG.append(time.strftime("%H:%M:%S ") + line)
        code = self.proc.wait()
        log(f"[agent] {self.name} finished (exit {code})")

    def running(self):
        return self.proc.poll() is None

    def write(self, text):
        try:
            self.proc.stdin.write(text + "\n")
            self.proc.stdin.flush()
        except Exception as e:
            log(f"[agent] could not send '{text}': {e}")

    def stop(self):
        """Ctrl+C first (the scripts stop the motors and save in their finally blocks)."""
        if not self.running():
            return
        log(f"[agent] stopping {self.name} ...")
        try:
            self.proc.send_signal(signal.SIGINT)
            self.proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()


def py(*args):
    return [sys.executable, *args]


def run_blocking(argv):
    r = subprocess.run(argv, cwd=HERE, capture_output=True, text=True, timeout=60)
    for line in (r.stdout + r.stderr).splitlines():
        if line.strip():
            log(line)
    return r.returncode


def handle(cmd, args):
    global job
    try:
        args = robot_commands.validate(cmd, args)
    except ValueError as e:
        log(f"[agent] rejected '{cmd}': {e}")
        return
    busy = job is not None and job.running()

    if cmd == "stop":
        if busy:
            threading.Thread(target=job.stop, daemon=True).start()
        else:
            log("[agent] nothing is running")
        return
    if cmd == "teach_cmd":
        if busy and job.teach:
            job.write(args["text"])
        else:
            log("[agent] not teaching right now - press Start teaching first")
        return
    if cmd == "teach_done":
        if busy and job.teach:
            job.write("done")
        return
    if busy:
        log(f"[agent] busy with {job.name}: press Stop first")
        return

    if cmd == "make_route":
        argv = py("make_row_route.py", "--plants", str(args["plants"]), "--drive", str(args["drive"]),
                  "--side", args["side"])
        if run_blocking(argv) == 0:
            run_blocking(py("teach_and_repeat.py", "show"))
        return
    if cmd == "start_replay":
        if not (HERE / "route.json").exists():
            log("[agent] no route yet: create a route or teach one first")
            return
        argv = py("teach_and_repeat.py", "replay", "--live")
        if args["leaf"]:
            argv.append("--leaf")
        if args["search_turns"]:
            argv += ["--search-turns", str(args["search_turns"])]
        if args["lidar"]:
            argv.append("--lidar")
        job = Job("scan run", argv)
    elif cmd == "teach_start":
        argv = py("teach_and_repeat.py", "teach", "--live")
        if args["leaf"]:
            argv.append("--leaf")
        if args["lidar"]:
            argv.append("--lidar")
        job = Job("teaching", argv, teach=True)
    elif cmd == "preview_start":
        job = Job("camera preview", py("live_sender.py"))


def status():
    running = job is not None and job.running()
    return {"running": running, "job": job.name if running else None, "teach": bool(running and job.teach),
            "route": (HERE / "route.json").exists(), "since": job.started if running else None}


def post(path, payload):
    req = urllib.request.Request(LAPTOP + path, data=json.dumps(payload).encode(), method="POST",
                                 headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(req, timeout=4).read().decode())


def main():
    if not LAPTOP:
        sys.exit("Set PMR_LAPTOP_URL first (source ~/pmr_ports.sh, or export PMR_LAPTOP_URL=http://<laptop-ip>:8000)")
    print(f"PMR agent running. Laptop: {LAPTOP}. Open the website > Robot control. Ctrl+C to quit.")
    ok = None
    try:
        while True:
            try:
                reply = post("/api/robot/agent", {"status": status(), "log": list(LOG)[-40:]})
                if ok is not True:
                    log("[agent] connected to the laptop")
                    ok = True
                for c in reply.get("commands", []):
                    handle(c.get("cmd"), c.get("args"))
            except Exception as e:
                if ok is not False:
                    print(f"[agent] laptop not reachable ({e}), retrying ...", flush=True)
                    ok = False
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\nstopping agent")
    finally:
        if job is not None and job.running():
            job.stop()


if __name__ == "__main__":
    main()
