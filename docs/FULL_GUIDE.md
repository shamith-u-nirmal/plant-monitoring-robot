# Detailed guide: ESP32 + Pi + laptop + dashboard

> Start with [SETUP.md](SETUP.md) for the short version. This is the detailed reference. The irrigation firmware is `esp32/smart_irrigation/smart_irrigation.ino`; older notes below that mention `irrigation_node.ino` refer to an earlier version that used a flow sensor and tank level sensor.

```
USB webcam --> Raspberry Pi 4 --(Wi-Fi, JPEG + plant label)--> LAPTOP: model + dashboard
                 |  USB serial                                  '--> class, confidence, status
                 v
              ESP32 --(2 PWM signals)--> ESC A (left) / ESC B (right) --> 4 motors
              MPU6050 (turns + heading-hold)
              pan + tilt servos (aim the Pi's camera at the leaves)
```

## QUICK START (final assembly, field day)

**Laptop (PowerShell)**
```powershell
cd plant-monitoring-robot\laptop
python laptop_server.py --model "..\models\best.pt"
```
Open http://localhost:8000. Note the IP it prints (for example `10.243.61.231`).

**Pi (every new terminal)**
```bash
cd ~/plant-monitoring-robot/pi
source ~/lidar_env/bin/activate
python3 find_ports.py --laptop http://<laptop-ip>:8000     # finds ESP32, LiDAR, camera (about 15 s)
source ~/pmr_ports.sh                                       # use the answers in this terminal
```

**Checks (about 3 minutes)**
```bash
python3 esp32_manual_test.py        # type: STATUS, then RIGHT 45, LEFT 45, FORWARD (Ctrl+C), QUIT
python3 live_sender.py              # website > Live view must say Live. Ctrl+C when done
```

**Control the robot from the website (recommended)**
```bash
python3 pi_agent.py                 # leave it running in its own terminal on the Pi
```
Then open **http://localhost:8000/#control** on the laptop: *Create route* (for a row of pots), *Start scan run*, *Stop*, or *Start teaching* and drive with the buttons, then *Scan this plant* and *Finish and save*. The red **STOP ROBOT** button appears on every page while the robot is busy. Add `--pin 1234` to `laptop_server.py` if other people share the hotspot: the website then asks for the PIN before it starts the robot (Stop never needs it). The website can only start the PMR scripts with checked settings, nothing else.

**Make the route and run (command line instead of the website)**
```bash
python3 make_row_route.py --plants 3 --drive 3 --side right     # pots in a straight row (see below)
python3 teach_and_repeat.py show                                # read the steps back
python3 teach_and_repeat.py replay --live --leaf                # drive, scan, results on the website
```
Add `--lidar` after `replay` only when you want the obstacle stop (not needed for a first run).

**Row or teach?** Pots in a straight row: use `make_row_route.py` (no teaching). First measure the speed on the real ground: `python3 teach_and_repeat.py teach`, type `f 2`, measure how many metres it moved; seconds per metre = 2 / metres; `--drive` = pot spacing in metres x seconds per metre. Pots scattered: use `teach` once at the field and type `f 2.5`, `r 90`, `c` (scan) ... The camera looks forward, so for pots beside the path the route turns 90 degrees toward each pot, scans, and turns back. Keep the lane 30 to 50 cm from the pots.

## USB ports (LiDAR, ESP32, camera)
Names like `/dev/ttyUSB0` change with plug order, so do not type them by hand. `python3 find_ports.py` asks each device who it is (the LiDAR answers an RPLidar info request, the ESP32 prints `ESP32 READY` or answers `STATUS`, the camera is the index that returns a picture) and saves the answer to `~/pmr_ports.sh`. After `source ~/pmr_ports.sh` every script uses the right ones automatically (`PMR_ESP32_PORT`, `PMR_LIDAR_PORT`, `PMR_CAMERA`, `PMR_LAPTOP_URL`). Run it again after re-plugging or rebooting. If it says NOT FOUND: use data USB cables (not charge-only), plug into the Pi's own USB sockets (a powered hub is better than a crowded one), and make sure the ESP32 has finished booting (about 5 s).

## SMART IRRIGATION from the website (separate ESP32)

**Wi-Fi is fine and adds no meaningful lag.** The ESP32 sends its readings to the laptop every 2 s (0.7 s while watering) and the reply carries any waiting command, so "Water now" reaches it in about 1 to 2 seconds. That is irrelevant for watering, and the ESP32 does not depend on it: it counts the water with the flow sensor itself and applies every safety rule itself, so a slow or lost connection cannot over-water. The manual override switch works with or without Wi-Fi.

**Steps**
1. Open `esp32/irrigation_node/irrigation_node.ino` in the Arduino IDE. Edit the three marked blocks: Wi-Fi, **pins (match your wiring)**, and calibration. Install the libraries "DHT sensor library" and "Adafruit Unified Sensor".
2. Flash it. In Serial Monitor (115200, Newline) set the network without re-flashing:
   `wifi MyHotspot MyPassword` then `server http://<laptop-ip>:8000` then `status`.
3. Start the laptop server as usual and open **http://localhost:8000/#irrigation** (the sidebar has an Irrigation page). The dot turns green when the node is connected.
4. **First test with a jug of water, not the field:** type `water 200` in Serial Monitor, or press *Water now* with 200 mL, and check the amount in the jug.

**Calibrate once**
- `SOIL_RAW_DRY` / `SOIL_RAW_WET`: read `raw=` from `status` with the probe in dry air and then in water.
- `PULSES_PER_LITRE`: the YF-S201 is about 450. Pour exactly 1 litre through it, read `pulses=` from `status` before and after, and set the difference.

**Things that bite**
- The ESP32 only joins **2.4 GHz** Wi-Fi (set the phone hotspot to 2.4 GHz).
- With Wi-Fi on, analog reads only work on **ADC1 pins (GPIO 32 to 39)**. Put the soil sensor on one of them (default GPIO 34).
- Many relay modules switch ON when the pin goes LOW (`RELAY_ACTIVE_LOW`). If the pump runs at boot, flip it.
- Put a flyback diode (1N4007, stripe toward +12 V) across the solenoid valve and across the pump motor if the relay modules do not have one.

**Safety built into the ESP32:** tank low stops the pump; no flow for 6 s stops it; 4 minutes maximum per run; website amounts are limited to 50 to 2000 mL; the website's Stop never needs the PIN. If you want to keep your own irrigation firmware, the only contract is: POST `key=value&key=value` text (soil, level, temp, hum, valve, pump, state, ml, target, auto, last_id, optional evt) to `/api/irrigation/node` every couple of seconds; the reply is `cmd=none` or `cmd=water&ml=300&id=7` (also `stop`, `auto_on`, `auto_off`).

## 1. Wiring

**Power (two separate supplies, one shared ground)**

| From | To |
|---|---|
| Power bank (USB) | Raspberry Pi (USB-C) |
| Pi USB port | ESP32 (micro-USB: power + serial) |
| Pi USB port | LiDAR adapter, USB webcam |
| 3S LiPo | Both ESC battery inputs (use one XT60 splitter or distribution board) |
| ESC A output | The 2 left motors, wired in parallel (same polarity) |
| ESC B output | The 2 right motors, wired in parallel (same polarity) |
| LiPo -> buck converter set to **5.0 V** (3 A or more) | Pan and tilt servo power (red wires) |

**ESP32 pins**

| ESP32 | Connects to |
|---|---|
| GPIO 25 | ESC A (left) signal wire (gray) |
| GPIO 26 | ESC B (right) signal wire (black) |
| GND | ESC A signal-lead ground **and** ESC B signal-lead ground (common ground) |
| 3V3 | MPU6050 VCC |
| GND | MPU6050 GND |
| GPIO 21 | MPU6050 SDA |
| GPIO 22 | MPU6050 SCL |
| GPIO 18 | PAN servo signal |
| GPIO 19 | TILT servo signal |
| GND | PAN and TILT servo ground (brown/black), and the buck converter ground |

**Rules that prevent most problems**
- ESC signal lead = 3 wires. Signal goes to the GPIO, the black/brown wire goes to ESP32 GND, and the **red wire (ESC 5 V output) stays disconnected**. Cover its end with tape. Joining it to a board that is also powered by USB can overheat the board.
- **Servos:** power them from the 5 V buck converter, never from the ESP32 pins. Set the buck to 5.0 V with a multimeter *before* plugging servos in, and put a 470 to 1000 uF capacitor across the servo power rails. Do not join the buck's 5 V to the ESP32 5V/VIN pin while USB is connected.
- Never power the ESP32 from the LiPo. It gets power only from the Pi's USB.
- The motor current must return to the LiPo through the thick battery wires, not through the thin signal ground. The signal ground is only a reference.
- Mount the MPU6050 flat and firm, near the middle of the chassis, with its Z axis pointing up and away from the motors.
- If the ESP32, an ESC or any chip is too hot to touch, unplug the LiPo straight away and re-check the wiring before powering up again.
- Tie every wire down away from the motors and tracks.

## 2. Arduino IDE setup (laptop, once)
- Board: "ESP32 Dev Module". Libraries (Sketch > Include Library > Manage Libraries): **ESP32Servo** and **MPU6050_light**.
- Each sketch must sit in a folder with the same name as the `.ino` (already the case here).

## 3. Test the motors alone (wheels or tracks off the ground)
1. Upload `esp32/motor_test/motor_test.ino`, open Serial Monitor (115200, Newline).
2. After `READY`, try `w`, `s`, `a`, `d`, then `+` to raise the power. Use `l 1400` / `r 1400` to test each ESC alone.
3. If the menu appears but **no motor moves** at any power: check the ESC switch and LED, the ESC battery lead, that the signal and ground wires are on the right pins, and try `l 1000` and `l 2000` (full range). If still nothing, upload `esp32/esc_calibrate/esc_calibrate.ino` and do the ESC's throttle-range setup from its manual with the signals that sketch sends.
4. Note the power level where all four motors start turning smoothly.

**Pan/tilt camera:** mount the camera on the pan/tilt bracket, upload `esp32/pantilt_test/pantilt_test.ino`, and use `a`/`d` (pan), `w`/`s` (tilt), `c` (centre), `t` (the sweep the robot will use). Check that it never hits a stop (buzzing means it does; narrow `PAN_MIN/MAX`, `TILT_MIN/MAX`). Note two things: does `d` turn the camera to the right, and does `w` tilt it up? If not, set `PAN_SIGN` / `TILT_SIGN` to `-1` in `pi/leaf_finder.py`.

## 4. Flash the real firmware
Upload `esp32/pmr_esp32/pmr_esp32.ino`. Keep the robot still for the first 5 seconds (ESC arming, then MPU calibration). Serial Monitor should end with `ESP32 READY - ESCs ARMED, MPU READY`. Then unplug the ESP32 from the laptop and plug it into the Pi.

Tuning lives at the top of the file:
- `PULSE_FORWARD/BACKWARD` (1300/1700) and `PULSE_TURN_FWD/BACK` (1200/1800): move toward 1000 / 2000 for more power.
- `HOLD_KP`, `HOLD_MAX_TRIM_US`: how hard it corrects drift. `HOLD_SIGN = -1` if it steers the wrong way.
- `PAN_MIN/MAX`, `TILT_MIN/MAX`, `SERVO_SPEED_DEG_S`: camera range and speed (slower = steadier picture). Keep the first four equal to the values in `leaf_finder.py`.
- New commands: `LOOK <pan> <tilt>`, `PAN <deg>`, `TILT <deg>`, `CENTER`. They answer only after the camera has arrived and settled.

## 5. Laptop: model + dashboard (PowerShell)
```powershell
cd plant-monitoring-robot\laptop
pip install ultralytics
python laptop_server.py --model "..\models\best.pt"
```
- It prints the dashboard address and the `export PMR_LAPTOP_URL=...` line for the Pi.
- Open **http://localhost:8000** in a browser (or `http://<laptop-ip>:8000` on a phone on the same hotspot). The page is styled like your Smart Farming app (dark green sidebar, cream background) with four pages: **Dashboard** (counts, live view, latest scans), **Live view**, **Plants**, **Scan history**.
- If the Pi cannot connect, run once in PowerShell **as Administrator**:
  `New-NetFirewallRule -DisplayName "PMR server" -Direction Inbound -Protocol TCP -LocalPort 8000 -Action Allow`
- Scans are saved in `laptop\data\` (photos + `scans.jsonl`) and survive restarts. Delete that folder for a fresh start.
- Works with one combined tomato/chilli/eggplant model or a single-crop model. Anything under 60% confidence shows as "uncertain".

## 6. Copy the Pi files (laptop PowerShell, from the package folder)
```powershell
scp -r pi pi@<pi-ip>:~/pmr
```
Then on the Pi:
```bash
ssh pi@<pi-ip>
cd ~/pmr
source ~/lidar_env/bin/activate
export PMR_LAPTOP_URL=http://<laptop-ip>:8000
ls /dev/ttyUSB*            # unplug the LiDAR to see which port is which
```
If the ESP32 is not `/dev/ttyUSB1`, add `--port /dev/ttyUSB0` to the commands below.

## 7. Pi checks, in this order
```bash
python3 esp32_manual_test.py          # type STATUS, then RIGHT 45, LEFT 45, then FORWARD (Ctrl+C stops)
python3 send_test_frame.py --plant 1 --repeat 3     # camera -> laptop -> check the dashboard
python3 plant_finder.py --lidar-test  # only if you use the LiDAR stop: FRONT/LEFT/RIGHT must match your hand
```
Straight-line check: type `FORWARD` and watch the robot. It should hold its heading. Compare with `HOLD OFF` then `FORWARD`. If it veers more with HOLD ON, set `HOLD_SIGN = -1` and re-flash.

## 7a. What the website shows while the robot works
- **Live view** (every page that has the camera card): a picture about once a second. If a leaf is in the picture the laptop draws a green box around it and shows the disease it detects right now; if there is no leaf it says **No leaf in view** (so it never reports a disease for the floor).
- **Scanning banner**: when the robot reaches a plant it shows "Scanning Plant 2 now...", and then the saved result under **Last robot scan**.
- The live picture is on by default during `replay` and `teach` (turn it off with `--no-live`).

## 7b. Live camera view on the website
The Pi sends a snapshot about once a second (photos, not video, so it does not lag) and the laptop classifies each one for the **Live view** page.
```bash
# while the robot runs a route (shares the camera):
python3 teach_and_repeat.py replay --live
# or on its own, e.g. while you drive by hand (do not run it together with another camera program):
python3 live_sender.py                       # --interval 2 for slower, --no-classify for the picture only
```
Live predictions are shown but **not saved**. Only the robot's real scans (the `c` steps) are saved to Plants and Scan history. If the picture says "Offline", the Pi is not sending: check `PMR_LAPTOP_URL` and that the laptop server is running.

## 8. Teach once, then repeat
```bash
python3 teach_and_repeat.py teach --lidar /dev/ttyUSB0      # leave out --lidar if you don't want it
# type:  f 2.5   r 90   f 1.5   c     (c = photograph + classify this plant)
python3 teach_and_repeat.py replay --lidar /dev/ttyUSB0
```
Results appear on the dashboard as plants are scanned, and in `route_results.csv` with the photos.

**No servos (fixed camera): use `--leaf`**
```bash
python3 teach_and_repeat.py replay --lidar /dev/ttyUSB0 --leaf
python3 teach_and_repeat.py replay --leaf --search-turns 2      # optional: look around with small body turns
```
At each plant the camera stays still. The code takes 3 pictures, keeps the sharpest, finds the biggest green leaf area and **crops the picture to it** (a digital zoom) before classifying, so the model sees the leaf and not the whole scene. If no leaf is in view it logs "no leaf found" and sends nothing to the dashboard. With `--search-turns N` it may also turn the robot body (25 degrees right, 25 left, then wider) to look for a leaf, then turns back to its original heading using the measured MPU angle (expect about 2 to 5 degrees of error per search, so leave it off if the next route step needs an exact heading).

Test it without driving:
```bash
python3 leaf_finder.py --analyse photo.jpg           # writes leaf_analysis.jpg and leaf_crop.jpg (the picture that would be classified)
python3 leaf_finder.py --demo-cam --classify --plant 1   # webcam only, no ESP32 needed; result appears on the dashboard
```
If it picks grass or soil instead of the leaf, tune `HSV_LOW/HSV_HIGH` and `MIN_BLOB` in `leaf_finder.py` using `--analyse`.

**With the pan/tilt camera** add `--pantilt` instead:
```bash
python3 teach_and_repeat.py replay --lidar /dev/ttyUSB0 --pantilt
```
At each plant the robot stays put while the camera sweeps a grid of poses (straight ahead first, and it skips the sweep if a leaf is already in the middle), picks the pose with the biggest sharp green area, centres on that leaf, takes 3 pictures, classifies the sharpest, and then looks straight ahead again. If no leaf is seen in any pose it logs "no leaf found" and sends nothing to the dashboard.

Test the finder alone first (no route needed):
```bash
python3 leaf_finder.py --analyse photo.jpg          # what counts as "leaf"? (writes leaf_analysis.jpg)
python3 leaf_finder.py --demo --classify --plant 1  # sweep, centre, classify, show on the dashboard
```
If the leaf drifts out of the picture while centring, flip `PAN_SIGN` or `TILT_SIGN`. If it keeps finding grass or soil as "leaf", tune `HSV_LOW/HSV_HIGH` and `MIN_BLOB` with `--analyse`.

The older marker-based mode still exists: `python3 plant_finder.py --ids 1` (needs printed ArUco markers).

## 9. Field-day checklist
Charged LiPo and power bank, laptop charger, phone hotspot (laptop and Pi on it), tape, zip ties, spare marker prints, a hand near the battery disconnect. Do a short test run (`f 1`, `r 90`) before the real route.

## Files
| Folder | File | Purpose |
|---|---|---|
| esp32/pmr_esp32 | pmr_esp32.ino | Main firmware: MPU turns, heading-hold, watchdog |
| esp32/motor_test | motor_test.ino | Motors-only serial test |
| esp32/esc_calibrate | esc_calibrate.ino | Sends the ESC calibration signals |
| esp32/irrigation_node | irrigation_node.ino | Smart irrigation ESP32: measured watering, safety, website control |
| esp32/pantilt_test | pantilt_test.ino | Pan/tilt servos alone: aim, limits, sweep |
| pi | teach_and_repeat.py | Teach a route, replay it, classify each plant |
| pi | leaf_finder.py | Finds the leaf: camera-only crop (`--leaf`) or pan/tilt sweep (`--pantilt`) |
| pi | remote_classifier.py, send_test_frame.py | Camera to laptop client and test |
| pi | live_sender.py | Sends camera snapshots to the dashboard Live view |
| pi | pi_agent.py | Runs on the Pi: starts/stops robot jobs when you press website buttons |
| pi, laptop | robot_commands.py | The short list of commands the website may send (identical copy in both folders) |
| laptop | leaf_gate.py | Live view: only classifies when a leaf is in the picture |
| pi | find_ports.py | Finds ESP32 / LiDAR / camera and saves them to ~/pmr_ports.sh |
| pi | make_row_route.py | Builds route.json for pots in a straight row |
| pi | esp32_manual_test.py | Manual driving and commands |
| pi | plant_finder.py, marker_vision.py, leaf_classifier.py | ArUco mode and local NCNN fallback |
| laptop | laptop_server.py, dashboard.py, dashboard.html | Model server and scanned-plants dashboard |
