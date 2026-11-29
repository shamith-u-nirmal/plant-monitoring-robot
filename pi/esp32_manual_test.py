"""
PMR - Manual command sender (for pmr_esp32.ino)
--------------------------------------------------------------------------
Type a command, it goes to the ESP32, and every line the ESP32 sends back is
printed until it acknowledges with "RECEIVED:".

Commands:
  FORWARD / BACKWARD   keeps driving (re-sends every 0.5 s) until you press Ctrl+C,
                       then sends STOP. (The firmware's watchdog stops the robot
                       if it hears nothing for 1.5 s.)
  LEFT / RIGHT         pivot 90 degrees (checked by the MPU)
  LEFT 20 / RIGHT 45   pivot that many degrees (5..180)
  HOLD ON / HOLD OFF   heading-hold (drive straight) on or off
  STATUS               yaw angle, hold state, current pulses
  STOP
  QUIT

Usage:   python3 esp32_manual_test.py [--port /dev/ttyUSB1]
"""

import argparse
import os
import time

import serial

ESP32_PORT = os.environ.get("PMR_ESP32_PORT", "/dev/ttyUSB1")   # set by: source ~/pmr_ports.sh (python3 find_ports.py)
BAUD = 115200

ap = argparse.ArgumentParser()
ap.add_argument("--port", default=ESP32_PORT)
args = ap.parse_args()

esp = serial.Serial(args.port, BAUD, timeout=1)
time.sleep(2)  # let the ESP32 finish its boot/arming sequence
print(f"Connected to ESP32 on {args.port}")
print(__doc__)


def send(cmd, wait=8.0):
    esp.reset_input_buffer()
    esp.write((cmd + "\n").encode())
    deadline = time.time() + wait
    while time.time() < deadline:
        if esp.in_waiting:
            line = esp.readline().decode(errors="ignore").strip()
            if line:
                print(f"ESP32: {line}")
                if line.startswith("RECEIVED:"):
                    return True
        time.sleep(0.01)
    print("(no acknowledgement)")
    return False


def valid(cmd):
    parts = cmd.split()
    if cmd in ("FORWARD", "BACKWARD", "STOP", "QUIT", "STATUS", "HOLD ON", "HOLD OFF"):
        return True
    if parts and parts[0] in ("LEFT", "RIGHT"):
        if len(parts) == 1:
            return True
        try:
            return 5 <= float(parts[1]) <= 180
        except ValueError:
            return False
    return False


try:
    while True:
        cmd = input("\nEnter command: ").strip().upper()
        if cmd == "QUIT":
            break
        if not valid(cmd):
            print("Invalid command (examples: FORWARD, STOP, LEFT, RIGHT 20, HOLD OFF, STATUS)")
            continue

        print(f">>> Sent: {cmd}")
        if cmd in ("FORWARD", "BACKWARD"):
            print("    driving - press Ctrl+C to stop")
            try:
                while True:
                    send(cmd, wait=1.0)
                    time.sleep(0.5)
            except KeyboardInterrupt:
                print("\n    stopping")
                send("STOP")
        else:
            send(cmd)
finally:
    try:
        send("STOP", wait=1.0)
    except Exception:
        pass
    esp.close()
    print("Serial connection closed.")
