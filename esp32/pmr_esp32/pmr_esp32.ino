/*
 * PMR - ESP32 low-level controller
 * Motors (2 ESCs) + MPU6050 turns + heading-hold + pan/tilt camera + watchdog
 * ------------------------------------------------------------------------
 * Commands (newline-terminated, case-insensitive):
 *   FORWARD | BACKWARD | STOP
 *   LEFT | RIGHT              -> pivot 90 degrees (MPU-checked)
 *   LEFT <deg> | RIGHT <deg>  -> pivot that many degrees, 5..180
 *   HOLD ON | HOLD OFF        -> heading-hold while driving (default ON)
 *   LOOK <pan> <tilt>         -> aim the camera (degrees, 90/90 = straight ahead)
 *   PAN <deg> | TILT <deg>    -> move one axis
 *   CENTER                    -> camera straight ahead
 *   STATUS                    -> yaw, hold state, motor pulses, pan/tilt
 *
 * Responses:
 *   "RECEIVED: <cmd>"              command done (LOOK/PAN/TILT/CENTER answer only AFTER
 *                                  the camera arrived and settled - safe to take a photo)
 *   "PT pan=.. tilt=.."            where the camera ended up
 *   "TURN_RESULT angle=.. ms=.."   measured rotation (+ = left/CCW, - = right/CW)
 *   "WATCHDOG STOP"                no command for CMD_TIMEOUT_MS while driving
 *   "UNKNOWN COMMAND: <cmd>"
 *
 * HEADING-HOLD: when FORWARD/BACKWARD starts, the current yaw is remembered. If the
 * chassis drifts off that heading (track slip, uneven motors) the two sides get
 * different pulses to steer it back. Set HOLD_SIGN to -1 if it corrects the wrong way.
 *
 * SAFETY: FORWARD/BACKWARD only run while the Pi keeps sending them (1.5 s watchdog).
 *
 * Wiring (see README.md):
 *   ESC A (Left)  signal -> GPIO 25 (gray)      ESC B (Right) signal -> GPIO 26 (black)
 *   MPU6050: VCC -> 3V3, GND -> GND, SDA -> GPIO 21, SCL -> GPIO 22
 *   PAN servo signal -> GPIO 18, TILT servo signal -> GPIO 19
 *   Servo power (red) from a separate 5 V supply (buck converter), NOT from the ESP32 pins.
 *   Every GND (ESC leads, servo supply, ESP32) joined. ESC red (BEC) wires: NOT connected.
 *
 * Libraries (Arduino IDE > Library Manager): "ESP32Servo", "MPU6050_light"
 */

#include <ESP32Servo.h>
#include <Wire.h>
#include <MPU6050_light.h>

Servo escLeft;
Servo escRight;
Servo panServo;
Servo tiltServo;
MPU6050 mpu(Wire);

const int ESC_LEFT_PIN  = 25;
const int ESC_RIGHT_PIN = 26;
const int PAN_PIN  = 18;
const int TILT_PIN = 19;

// ---- Pulse widths (us). Forward = BELOW 1500, backward = ABOVE 1500. ----
const int PULSE_STOP     = 1500;
const int PULSE_FORWARD  = 1300;
const int PULSE_BACKWARD = 1700;
const int PULSE_TURN_FWD  = 1200;
const int PULSE_TURN_BACK = 1800;

// ---- Turning ----
const float DEFAULT_TURN_DEG = 90.0;
const float MIN_TURN_DEG = 5.0;
const float MAX_TURN_DEG = 180.0;
const unsigned long MIN_TURN_MS = 400;        // only for turns >= 45 deg (vibration-spike guard)
const unsigned long CMD_TIMEOUT_MS = 1500;    // watchdog for FORWARD/BACKWARD

// ---- Heading-hold ----
const float HOLD_KP = 6.0f;          // us of steering per degree of drift
const float HOLD_MAX_TRIM_US = 60.0f;
const float HOLD_DEADBAND_DEG = 1.5f;
const int   HOLD_SIGN = 1;           // flip to -1 if it steers the wrong way

// ---- Pan / tilt camera ----
// Limits keep the camera inside its mechanical range. Check them by hand first and narrow if it hits a stop.
const float PAN_MIN  = 10,  PAN_MAX  = 170, PAN_HOME  = 90;
const float TILT_MIN = 40,  TILT_MAX = 140, TILT_HOME = 90;
const float SERVO_SPEED_DEG_S = 90.0f;      // slew rate: slower = steadier picture, less vibration
const int   SERVO_US_MIN = 500, SERVO_US_MAX = 2400;   // SG90 / MG90S / MG996R style servos
const unsigned long SETTLE_MS = 250;        // wait after arriving so the picture is sharp

bool holdEnabled = true;
int  driveDir = 0;                   // +1 forward, -1 backward, 0 not driving
bool isDriving = false;
float targetYaw = 0;
unsigned long lastCmdMs = 0;
int curLeft = PULSE_STOP, curRight = PULSE_STOP;

float panCur = PAN_HOME,  panTgt = PAN_HOME;
float tiltCur = TILT_HOME, tiltTgt = TILT_HOME;
int lastPanUs = 0, lastTiltUs = 0;
unsigned long lastServoMs = 0;

void driveMotors(int leftPulse, int rightPulse) {
  leftPulse  = constrain(leftPulse, 1000, 2000);
  rightPulse = constrain(rightPulse, 1000, 2000);
  escLeft.writeMicroseconds(leftPulse);
  escRight.writeMicroseconds(rightPulse);
  curLeft = leftPulse;
  curRight = rightPulse;
}

void stopMotors() {
  driveMotors(PULSE_STOP, PULSE_STOP);
  isDriving = false;
  driveDir = 0;
}

// ------------------------------------------------------------------ pan / tilt
int angleToUs(float deg) {
  return SERVO_US_MIN + (int)(deg * (SERVO_US_MAX - SERVO_US_MIN) / 180.0f);
}

float approachValue(float cur, float tgt, float step) {
  if (fabs(tgt - cur) <= step) return tgt;
  return cur + (tgt > cur ? step : -step);
}

void writeServos() {
  int p = angleToUs(panCur), t = angleToUs(tiltCur);
  if (p != lastPanUs)  { panServo.writeMicroseconds(p);  lastPanUs = p; }
  if (t != lastTiltUs) { tiltServo.writeMicroseconds(t); lastTiltUs = t; }
}

void serviceServos() {
  unsigned long now = millis();
  if (now - lastServoMs < 20) return;
  float step = SERVO_SPEED_DEG_S * (now - lastServoMs) / 1000.0f;
  lastServoMs = now;
  panCur  = approachValue(panCur,  panTgt,  step);
  tiltCur = approachValue(tiltCur, tiltTgt, step);
  writeServos();
}

bool servosAtTarget() {
  return fabs(panCur - panTgt) < 0.5f && fabs(tiltCur - tiltTgt) < 0.5f;
}

// Keeps the yaw integrator, servos, watchdog and heading-hold alive. Called from loop() and every wait loop.
void service();

// Move the camera and answer only when it has arrived and settled.
void lookAt(float pan, float tilt) {
  panTgt  = constrain(pan,  PAN_MIN,  PAN_MAX);
  tiltTgt = constrain(tilt, TILT_MIN, TILT_MAX);
  unsigned long deadline = millis() + 5000;
  while (!servosAtTarget() && millis() < deadline) {
    service();
    delay(5);
  }
  unsigned long t0 = millis();
  while (millis() - t0 < SETTLE_MS) {
    service();
    delay(5);
  }
  Serial.print("PT pan=");
  Serial.print(panCur);
  Serial.print(" tilt=");
  Serial.println(tiltCur);
}

// ------------------------------------------------------------------ setup
void setup() {
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  escLeft.setPeriodHertz(50);
  escRight.setPeriodHertz(50);
  panServo.setPeriodHertz(50);
  tiltServo.setPeriodHertz(50);
  escLeft.attach(ESC_LEFT_PIN, 1000, 2000);
  escRight.attach(ESC_RIGHT_PIN, 1000, 2000);
  panServo.attach(PAN_PIN, SERVO_US_MIN, SERVO_US_MAX);
  tiltServo.attach(TILT_PIN, SERVO_US_MIN, SERVO_US_MAX);

  stopMotors();
  writeServos();                 // camera straight ahead during ESC arming
  delay(3000);                   // ESC arming - keep the robot still and the wheels clear

  Wire.begin();  // SDA=21, SCL=22
  byte mpuStatus = mpu.begin();
  Serial.print("MPU init status: ");
  Serial.println(mpuStatus);                    // 0 = OK
  Serial.println("Calibrating MPU - keep still...");
  delay(1000);
  mpu.calcOffsets();
  Serial.println("MPU calibrated.");

  lastCmdMs = millis();
  lastServoMs = millis();
  Serial.println("ESP32 READY - ESCs ARMED, MPU READY, CAMERA CENTERED");
}

// ------------------------------------------------------------------ driving
// Steer back to targetYaw. yaw error > 0 means the robot drifted LEFT (CCW).
// Same formula for forward and backward: left = base - trim, right = base + trim.
void applyHeadingHold(int basePulse) {
  float err = (mpu.getAngleZ() - targetYaw) * HOLD_SIGN;
  float trim = 0;
  if (fabs(err) > HOLD_DEADBAND_DEG) {
    trim = constrain(HOLD_KP * err, -HOLD_MAX_TRIM_US, HOLD_MAX_TRIM_US);
  }
  driveMotors(basePulse - (int)trim, basePulse + (int)trim);
}

void startDrive(int dir) {
  if (!isDriving || driveDir != dir) {          // new drive: remember the heading
    mpu.update();
    targetYaw = mpu.getAngleZ();
  }
  driveDir = dir;
  isDriving = true;
  int base = (dir > 0) ? PULSE_FORWARD : PULSE_BACKWARD;
  if (holdEnabled) applyHeadingHold(base);
  else driveMotors(base, base);
}

void service() {
  mpu.update();
  serviceServos();
  if (isDriving) {
    if (millis() - lastCmdMs > CMD_TIMEOUT_MS) {  // watchdog
      stopMotors();
      Serial.println("WATCHDOG STOP");
    } else if (holdEnabled) {
      applyHeadingHold(driveDir > 0 ? PULSE_FORWARD : PULSE_BACKWARD);
    }
  }
}

// direction: +1 = RIGHT (clockwise), -1 = LEFT (counter-clockwise)
void turnByAngle(int direction, float targetDeg) {
  targetDeg = constrain(targetDeg, MIN_TURN_DEG, MAX_TURN_DEG);
  float tolerance = min(5.0f, targetDeg * 0.15f);                 // 20 deg -> 3, 90 deg -> 5
  unsigned long timeoutMs = 2000UL + (unsigned long)(targetDeg * 80.0f);
  unsigned long minMs = (targetDeg >= 45.0f) ? MIN_TURN_MS : 0;

  mpu.update();
  float startAngle = mpu.getAngleZ();
  unsigned long startTime = millis();
  unsigned long lastPrint = millis();

  if (direction > 0) driveMotors(PULSE_TURN_FWD, PULSE_TURN_BACK);   // RIGHT pivot
  else               driveMotors(PULSE_TURN_BACK, PULSE_TURN_FWD);   // LEFT pivot

  while (true) {
    mpu.update();
    serviceServos();
    float rotated = fabs(mpu.getAngleZ() - startAngle);

    if (millis() - lastPrint >= 500) {
      Serial.print("  ...rotated so far: ");
      Serial.print(rotated);
      Serial.println(" deg");
      lastPrint = millis();
    }
    if (millis() - startTime >= minMs && rotated >= (targetDeg - tolerance)) break;
    if (millis() - startTime > timeoutMs) {
      Serial.print("TURN TIMEOUT - only reached ");
      Serial.print(rotated);
      Serial.println(" deg, stopping anyway");
      break;
    }
    delay(5);
  }

  stopMotors();
  delay(150);                      // let the chassis settle before the final reading
  mpu.update();
  float actualRotated = mpu.getAngleZ() - startAngle;   // signed: + = left/CCW

  Serial.print("TURN_RESULT angle=");
  Serial.print(actualRotated);
  Serial.print(" ms=");
  Serial.println(millis() - startTime);
}

// "LEFT 20" -> 20.0 ; "LEFT" -> 90.0
float parseTurnAngle(const String &cmd, int prefixLen) {
  String rest = cmd.substring(prefixLen);
  rest.trim();
  if (rest.length() == 0) return DEFAULT_TURN_DEG;
  float v = rest.toFloat();
  if (v <= 0) return DEFAULT_TURN_DEG;
  return v;
}

// ------------------------------------------------------------------ main loop
void loop() {
  service();

  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd.length() == 0) return;
    lastCmdMs = millis();
    float a = 0, b = 0;

    if (cmd == "FORWARD") {
      startDrive(+1);
    } else if (cmd == "BACKWARD") {
      startDrive(-1);
    } else if (cmd.startsWith("LEFT")) {
      stopMotors();
      turnByAngle(-1, parseTurnAngle(cmd, 4));
      lastCmdMs = millis();
    } else if (cmd.startsWith("RIGHT")) {
      stopMotors();
      turnByAngle(1, parseTurnAngle(cmd, 5));
      lastCmdMs = millis();
    } else if (cmd == "STOP") {
      stopMotors();
    } else if (cmd == "HOLD ON") {
      holdEnabled = true;
    } else if (cmd == "HOLD OFF") {
      holdEnabled = false;
    } else if (cmd.startsWith("LOOK") && sscanf(cmd.c_str(), "LOOK %f %f", &a, &b) == 2) {
      lookAt(a, b);
      lastCmdMs = millis();
    } else if (cmd.startsWith("PAN") && sscanf(cmd.c_str(), "PAN %f", &a) == 1) {
      lookAt(a, tiltTgt);
      lastCmdMs = millis();
    } else if (cmd.startsWith("TILT") && sscanf(cmd.c_str(), "TILT %f", &a) == 1) {
      lookAt(panTgt, a);
      lastCmdMs = millis();
    } else if (cmd == "CENTER") {
      lookAt(PAN_HOME, TILT_HOME);
      lastCmdMs = millis();
    } else if (cmd == "STATUS") {
      Serial.print("STATUS yaw=");
      Serial.print(mpu.getAngleZ());
      Serial.print(" hold=");
      Serial.print(holdEnabled ? "ON" : "OFF");
      Serial.print(" driving=");
      Serial.print(isDriving ? "YES" : "NO");
      Serial.print(" left=");
      Serial.print(curLeft);
      Serial.print(" right=");
      Serial.print(curRight);
      Serial.print(" pan=");
      Serial.print(panCur);
      Serial.print(" tilt=");
      Serial.println(tiltCur);
    } else {
      Serial.print("UNKNOWN COMMAND: ");
      Serial.println(cmd);
      return;
    }

    Serial.print("RECEIVED: ");
    Serial.println(cmd);
  }
}
