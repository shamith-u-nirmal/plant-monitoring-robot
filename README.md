# Plant Monitoring Robot with Smart Irrigation Valve

A low-cost tracked robot that drives to each plant, photographs a leaf and detects disease with a YOLO26 classifier, plus a companion ESP32 irrigation unit that waters by soil moisture. Both are monitored and controlled from one web dashboard.

Final-year project, Department of Robotics and Automation Engineering, Sahyadri College of Engineering & Management, Mangaluru (2026-27).

<p align="center">
  <img src="media/robot.jpg" alt="The tracked plant monitoring robot with LiDAR and camera" height="360">
  &nbsp;&nbsp;
  <img src="media/irrigation-unit.jpg" alt="The smart irrigation unit with soil moisture probe and water outlet" height="360">
</p>
<p align="center"><em>Left: the robot. Right: the smart irrigation unit.</em></p>

> **Demo video:** the complete system was demonstrated working live to the judges, but no video was recorded at the time. A demo video will be added here.

---

## What it does

- **Moves along crop rows.** Tracked chassis, low to the ground, for crops under about 15 cm tall. Routes are taught once by driving the robot (teach and repeat) and then replayed.
- **Detects leaf diseases.** At each plant the robot stops, a USB webcam captures a leaf, and a YOLO26 classification model on a laptop server returns the crop, disease and confidence in about 0.15 s over Wi-Fi.
- **Avoids false results.** A leaf check skips frames with no leaf in view. Predictions below 60% confidence are marked *Uncertain* instead of being reported as a disease.
- **Waters by soil moisture.** A separate ESP32 unit reads soil moisture, temperature and humidity, and switches a 12 V pump and solenoid valve to deliver a measured amount of water, manually or automatically.
- **One dashboard for everything.** Live camera view, per-plant scan history, robot control and irrigation control in a browser.

## System overview

```mermaid
flowchart LR
    subgraph Robot
        CAM["USB webcam"] --> PI["Raspberry Pi 4"]
        LIDAR["RPLIDAR A1M8"] --> PI
        PI -->|"USB serial"| ESP1["ESP32 drive controller"]
        IMU["MPU6050"] --> ESP1
        ESP1 -->|"PWM"| ESC["2 x brushed ESC"]
        ESC --> MOT["4 x DC gear motors"]
    end
    subgraph Irrigation["Irrigation unit"]
        SOIL["Soil moisture sensor"] --> ESP2["ESP32 irrigation controller"]
        DHT["DHT11 / DHT22"] --> ESP2
        ESP2 --> RELAY["Relay"]
        RELAY --> PV["12 V pump + solenoid valve"]
    end
    PI -->|"Wi-Fi: leaf photo"| LAP["Laptop: YOLO26 model + dashboard"]
    LAP -->|"class + confidence"| PI
    ESP2 <-->|"Wi-Fi: readings and commands"| LAP
    LAP --> WEB["Web dashboard in browser"]
```

All devices join the same 2.4 GHz Wi-Fi hotspot. The laptop runs the model and the website; the Pi and the irrigation ESP32 talk to it over HTTP.

## Hardware

| Part | Used for |
|---|---|
| Raspberry Pi 4 | Route execution, camera, LiDAR, talking to the laptop |
| ESP32 (robot) + MPU6050 | Motor control, closed-loop turns and heading hold |
| 2 x brushed ESC (Hobbywing QuicRun 1060) + 4 x DC gear motors | Tracked drive |
| RPLIDAR A1M8 | Obstacle sensing and mapping |
| USB webcam | Leaf images |
| 3S LiPo (motors) + 5 V power bank (Pi and electronics) | Robot power |
| ESP32 (irrigation) | Irrigation controller and its own web page |
| Soil moisture sensor, DHT11/DHT22 | Soil, air temperature and humidity |
| 1-channel 5 V relay, 12 V DC pump, 12 V solenoid valve, buck converter | Water delivery |

## Disease detection model

- **Model:** Ultralytics YOLO26m classification, input 224 x 224
- **Data:** about 20,700 leaf images, 35 classes across eggplant (7), chilli (8) and tomato (20)
- **Training:** stopped at epoch 33 (early stopping); best weights from epoch 8

**Test-set results** (computed from the per-class results in [docs/RESULTS.md](docs/RESULTS.md)):

| Crop | Classes | Test images | Correct | Accuracy |
|---|---|---|---|---|
| Eggplant | 7 | 317 | 296 | 93.4% |
| Chilli | 8 | 647 | 627 | 96.9% |
| Tomato | 20 | 1141 | 630 | 55.2% |
| **All** | **35** | **2105** | **1553** | **73.8%** |

Tomato is weaker because the tomato images came from two datasets with different names for the same diseases (for example `Tomato_Early_blight` and `Tomato early_blight`), so 9 tomato classes are duplicates the model is forced to tell apart. Merging them is the main planned improvement.

<p align="center">
  <img src="media/training-curves.jpg" alt="Training loss, validation loss, top-1 and top-5 accuracy over 33 epochs" width="48%">
  <img src="media/confusion-matrix.jpg" alt="Normalised confusion matrix for the 35 classes" width="48%">
</p>

The trained weights (`best.pt`) are not stored in this repo. See [models/README.md](models/README.md).

## Repository layout

```
esp32/
  pmr_esp32/          robot drive controller (ESCs, MPU6050 turns, serial commands)
  smart_irrigation/   irrigation unit: soil + DHT, pump/valve relay, own web page, link to dashboard
  esc_calibrate/      one-time ESC calibration
  motor_test/         motor test
  pantilt_test/       camera pan/tilt servo test
laptop/
  laptop_server.py    loads the model, serves the dashboard and the classification API
  dashboard.py/.html  web dashboard: live view, plants, scan history, robot and irrigation control
  leaf_gate.py        leaf check before classifying
pi/
  pi_agent.py         runs robot jobs started from the dashboard
  teach_and_repeat.py teach a route by driving, then replay it and scan each plant
  find_ports.py       finds the ESP32, LiDAR and camera ports
  live_sender.py      sends live camera frames to the dashboard
  ...                 LiDAR, leaf finder, offline NCNN classifier, test tools
docs/
  SETUP.md            step-by-step setup and daily run
  FULL_GUIDE.md       detailed reference
  RESULTS.md          per-class test results
```

## Getting started

Short version (full steps in [docs/SETUP.md](docs/SETUP.md)):

1. **Laptop:** `pip install -r laptop/requirements.txt`, put `best.pt` in `models/`, then
   `cd laptop` and `python laptop_server.py --model ../models/best.pt`. Open http://localhost:8000.
2. **Robot ESP32:** flash `esp32/pmr_esp32/pmr_esp32.ino` and connect it to the Pi by USB.
3. **Irrigation ESP32:** flash `esp32/smart_irrigation/smart_irrigation.ino`, then in Serial Monitor:
   `wifi <hotspot> <password>` and `server http://<laptop-ip>:8000`.
4. **Pi:** `python3 find_ports.py --laptop http://<laptop-ip>:8000`, `source ~/pmr_ports.sh`, `python3 pi_agent.py`.
5. Use the dashboard to start a scan run and control irrigation.

## Limitations

- Tomato accuracy is low because of duplicate classes in the merged dataset (see above).
- The tracks slipped on soft soil during field trials, and loose wires could catch in the tracks.
- There are no wheel encoders, so straight-line moves are timed. Turns are closed-loop with the MPU6050.
- Water volume is timed from a calibrated pump flow rate (mL/s) because there is no flow sensor.
- The model runs on the laptop, so the robot needs Wi-Fi. An older eggplant-only NCNN model can run on the Pi offline.

## Future work

- Merge the duplicate tomato labels and retrain.
- Improve traction (track material, weight balance) and tidy the wiring.
- Add wheel encoders and SLAM-based localisation instead of timed driving.
- Add a flow sensor for exact water volumes, and ESP32 deep sleep to cut idle power.
- Move the dashboard from the local hotspot to internet access.

## Team

Harthik, Mahamood Khan Nasir Khan, Shamith U Nirmal and KV Hemanth Kiran.

Guided by Mr. Vinay B U and Mr. Adesh Padival, Department of Robotics and Automation Engineering, Sahyadri College of Engineering & Management, Mangaluru.

<p align="center"><img src="media/team.jpg" alt="Project team with the robot" height="320"> &nbsp; <img src="media/team-at-work.jpg" alt="Team working on the dashboard and code" height="320"></p>

## License

[MIT](LICENSE)
