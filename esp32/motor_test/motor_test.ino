/*
 * PMR - Motor test (ESP32 + 2 ESCs + 4 motors, nothing else)
 * ----------------------------------------------------------------------------
 *   ESC A (Left)  -> GPIO 25 (GRAY)   drives the 2 left motors
 *   ESC B (Right) -> GPIO 26 (BLACK)  drives the 2 right motors
 *   ESC grounds and ESP32 GND must be common.
 *
 * Open Tools > Serial Monitor: 115200 baud, line ending = "Newline".
 * Type a command and press Enter. Every move runs for 2 seconds and then stops
 * by itself; typing anything while it runs stops it early.
 *
 *   w        both sides FORWARD
 *   s        both sides BACKWARD
 *   a        pivot LEFT   (left side back, right side forward)
 *   d        pivot RIGHT  (left side forward, right side back)
 *   x        STOP
 *   +  /  -  power up / down by 10 %   (starts at 30 %, range 10..100)
 *   l 1400   run ONLY the left ESC at a raw pulse (1000..2000, 1500 = stop)
 *   r 1600   run ONLY the right ESC at a raw pulse
 *   t        auto test: forward, backward, pivot left, pivot right at current power
 *   ?        show this menu
 *
 * Power maps to pulse width:  30 % -> 1350 / 1650 us,  100 % -> 1000 / 2000 us.
 * Same convention as the main firmware: forward = pulse BELOW 1500.
 * If one side spins the wrong way, swap that ESC's two motor wires.
 */

#include <ESP32Servo.h>

Servo escLeft;
Servo escRight;

const int ESC_LEFT_PIN  = 25;   // GRAY
const int ESC_RIGHT_PIN = 26;   // BLACK
const int STOP_US = 1500;
const unsigned long RUN_MS = 2000;

int power = 30;                 // percent
int curL = STOP_US, curR = STOP_US;

int offsetUs() { return power * 5; }

void setPulses(int l, int r) {
  l = constrain(l, 1000, 2000);
  r = constrain(r, 1000, 2000);
  escLeft.writeMicroseconds(l);
  escRight.writeMicroseconds(r);
  curL = l;
  curR = r;
}

void stopMotors() { setPulses(STOP_US, STOP_US); }

// smooth start so the motors do not hit the battery with one big current spike
void rampTo(int l, int r, int ms) {
  int steps = ms / 10;
  int sl = curL, sr = curR;
  for (int i = 1; i <= steps; i++) {
    setPulses(sl + (l - sl) * i / steps, sr + (r - sr) * i / steps);
    delay(10);
  }
  setPulses(l, r);
}

void runFor(const char* name, int l, int r) {
  Serial.printf("%s  (left %d us, right %d us, power %d%%)\n", name, l, r, power);
  rampTo(l, r, 300);
  unsigned long end = millis() + RUN_MS;
  while (millis() < end) {
    if (Serial.available()) {               // any key = stop early
      while (Serial.available()) Serial.read();
      break;
    }
    delay(5);
  }
  stopMotors();
  Serial.println("stopped");
}

void menu() {
  Serial.println("\nCommands: w fwd | s back | a pivot-left | d pivot-right | x stop");
  Serial.println("          + / - power | l <us> | r <us> | t auto test | ? menu");
  Serial.printf("Power now %d%%  (forward = %d us, backward = %d us)\n",
                power, STOP_US - offsetUs(), STOP_US + offsetUs());
}

void setup() {
  Serial.begin(115200);
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  escLeft.attach(ESC_LEFT_PIN, 1000, 2000);
  escRight.attach(ESC_RIGHT_PIN, 1000, 2000);
  stopMotors();
  Serial.println("\nArming ESCs (3 s) - keep the wheels clear ...");
  delay(3000);
  Serial.println("READY");
  menu();
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;

  char c = line.charAt(0);
  int v = 0;
  bool hasValue = sscanf(line.c_str() + 1, "%d", &v) == 1;
  int off = offsetUs();

  if (c == 'w')      runFor("FORWARD",     STOP_US - off, STOP_US - off);
  else if (c == 's') runFor("BACKWARD",    STOP_US + off, STOP_US + off);
  else if (c == 'a') runFor("PIVOT LEFT",  STOP_US + off, STOP_US - off);
  else if (c == 'd') runFor("PIVOT RIGHT", STOP_US - off, STOP_US + off);
  else if (c == 'x') { stopMotors(); Serial.println("stopped"); }
  else if (c == '+') { power = min(100, power + 10); menu(); }
  else if (c == '-') { power = max(10, power - 10); menu(); }
  else if (c == 'l' && hasValue) runFor("LEFT ESC ONLY",  v, STOP_US);
  else if (c == 'r' && hasValue) runFor("RIGHT ESC ONLY", STOP_US, v);
  else if (c == 't') {
    runFor("FORWARD",     STOP_US - off, STOP_US - off);  delay(1500);
    runFor("BACKWARD",    STOP_US + off, STOP_US + off);  delay(1500);
    runFor("PIVOT LEFT",  STOP_US + off, STOP_US - off);  delay(1500);
    runFor("PIVOT RIGHT", STOP_US - off, STOP_US + off);
    Serial.println("test done");
  }
  else menu();
}
