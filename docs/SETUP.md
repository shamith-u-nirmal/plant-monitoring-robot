# Setup: robot + irrigation on one dashboard

```
                 LAPTOP  (laptop_server.py = model + website at http://localhost:8000)
                  ^   ^
          Wi-Fi   |   |   Wi-Fi
                  |   |
   Raspberry Pi --'   '-- Irrigation ESP32 (pump + valve + soil + DHT)
   (camera, LiDAR)
        | USB
   Robot ESP32 -> 2 ESCs -> 4 motors
```
Everything joins the **same 2.4 GHz phone hotspot**. The laptop IP is the only address you need, and you type it in 2 places (Pi and irrigation ESP32).

---

## A. One-time setup

### A1. Irrigation ESP32 wiring (1-channel relay)
| From | To |
|---|---|
| Soil sensor VCC / GND / AO | ESP32 3V3 / GND / **GPIO 34** |
| DHT VCC / GND / DATA | ESP32 3V3 / GND / **GPIO 4** |
| Relay VCC / GND / IN | Buck **5V** / GND / ESP32 **GPIO 26** |
| ESP32 VIN / GND | Buck 5V / GND |
| 12V+ | Buck IN+ and relay **COM** |
| Relay **NO** | Pump (+) and Valve (+) |
| Pump (−), Valve (−) | 12V− (= Buck IN−). All grounds common |

* Set the buck to **5.0 V** with a multimeter before connecting anything.
* 1N4007 diode across the valve (stripe on +).
* Relay must click when you touch IN to GND. If it only lights green but does not click, VCC is not really 5 V.
* **Never** power the relay from the LiPo (it is a 5 V relay).

### A2. Flash the irrigation ESP32 (Arduino IDE, laptop)
1. Library Manager: install **DHT sensor library** (Adafruit) and **Adafruit Unified Sensor**. Board: **ESP32 Dev Module**.
2. Open `esp32/smart_irrigation/smart_irrigation.ino`. If your DHT is the white one, change `DHT11` to `DHT22`. Upload.
3. Serial Monitor, **115200**, line ending **Newline**. Type (with your own values):
   ```
   wifi MyHotspot MyPassword
   server http://<laptop-ip>:8000
   status
   ```
   It saves these and remembers them after power-off.
4. Calibrate once:
   * `cal 10`, catch the water in a measuring jug, then `mlps <mL in the jug>`
   * probe in dry soil: `soildry`. Probe in a cup of water: `soilwet`
5. **Relay check:** after boot the relay must be **OFF** (no green light). If it is ON at boot and turns off when watering, change `RELAY_ACTIVE_LOW` to `false` and upload again.

### A3. Robot ESP32
Flash `esp32/pmr_esp32/pmr_esp32.ino` (calibrate the ESCs once with `esp32/esc_calibrate`). Plug it into the Pi by USB.

### A4. Laptop
```powershell
git clone https://github.com/<your-username>/plant-monitoring-robot.git
cd plant-monitoring-robot
pip install -r laptop/requirements.txt
```
Put the trained model at `models/best.pt` (see `models/README.md`).

### A5. Pi
```bash
git clone https://github.com/<your-username>/plant-monitoring-robot.git ~/plant-monitoring-robot
python3 -m venv ~/lidar_env && source ~/lidar_env/bin/activate
pip install -r ~/plant-monitoring-robot/pi/requirements.txt
```

---

## B. Every time (field day): 4 steps

**1. Power on:** hotspot on, then laptop, Pi + robot ESP32 (power bank), LiPo for the motors, 12 V for the irrigation box.

**2. Laptop (PowerShell):**
```powershell
cd plant-monitoring-robot\laptop
python laptop_server.py --model ..\models\best.pt
```
It prints the laptop IP. If it is **different** from last time, type `server http://<new-ip>:8000` in the irrigation ESP32's Serial Monitor again (step A2.3), and use the new IP on the Pi.

**3. Pi (SSH from the laptop):**
```bash
ssh pi@<pi-ip>
cd ~/plant-monitoring-robot/pi
source ~/lidar_env/bin/activate
python3 find_ports.py --laptop http://<laptop-ip>:8000
source ~/pmr_ports.sh
python3 pi_agent.py
```
Leave it running.

**4. Open http://localhost:8000 on the laptop.** That's it:
* **Robot control:** Create route → Start scan run. Red **STOP ROBOT** stops it.
* **Live view:** camera picture + disease detected right now.
* **Plants / Scan history:** saved results per plant.
* **Irrigation:** soil, temperature, humidity, **Water now** (mL), Stop, Automatic watering.

Backup: the irrigation box also has its own page at `http://<irrigation-esp32-ip>` (printed in its Serial Monitor), which works even if the laptop is off.

---

## C. If something doesn't work
| You see | Do this |
|---|---|
| Irrigation page: "node not connected" | Irrigation Serial Monitor → `status`. Wrong laptop IP? Type `server http://<laptop-ip>:8000`. Windows firewall popup → Allow. |
| Water now: blue LED solid but no water | Relay not clicking → relay VCC must be 5 V (A1). Relay clicks but no water → test the pump without the valve (many valves need more pressure than a small pump gives). |
| Robot control: "agent not connected" | On the Pi: is `pi_agent.py` running? Is the laptop IP right? |
| Live view "Offline" | Start scan run or Camera preview on Robot control; only one camera program at a time. |
| Robot sends junk / doesn't move | Run `find_ports.py` again; LiPo charged; ESC grounds joined to ESP32 GND. |
