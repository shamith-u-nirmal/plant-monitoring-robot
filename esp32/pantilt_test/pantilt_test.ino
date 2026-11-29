/*
 * PMR - Pan/tilt camera test (ESP32 + 2 servos only)
 * ----------------------------------------------------------------------------
 *   PAN servo signal  -> GPIO 18        TILT servo signal -> GPIO 19
 *   Servo power (red) -> separate 5 V supply (buck converter), NOT the ESP32 pins
 *   Servo ground (brown/black) -> ESP32 GND and the 5 V supply ground
 *
 * Serial Monitor: 115200 baud, line ending = Newline. Mount the camera, then:
 *   a / d      pan  left / right  by 5 degrees      (see which way the camera turns)
 *   w / s      tilt up / down     by 5 degrees
 *   c          centre (90, 90)
 *   l 60 100   go to pan 60, tilt 100
 *   t          sweep demo: every pan/tilt pose the scanner will use
 *
 * Note which keys turn the camera the way you expect. If the picture moves the "wrong way"
 * when the Pi corrects, flip PAN_SIGN / TILT_SIGN in leaf_finder.py.
 * Narrow PAN_MIN/MAX and TILT_MIN/MAX below if a servo hits a stop (buzzing = hitting a stop).
 */

#include <ESP32Servo.h>

Servo panServo, tiltServo;
const int PAN_PIN = 18, TILT_PIN = 19;
const float PAN_MIN = 10, PAN_MAX = 170, TILT_MIN = 40, TILT_MAX = 140;
float pan = 90, tilt = 90;

void go(float p, float t) {
  pan = constrain(p, PAN_MIN, PAN_MAX);
  tilt = constrain(t, TILT_MIN, TILT_MAX);
  panServo.writeMicroseconds(500 + (int)(pan * 1900 / 180.0f));
  tiltServo.writeMicroseconds(500 + (int)(tilt * 1900 / 180.0f));
  Serial.printf("pan %.0f  tilt %.0f\n", pan, tilt);
}

void sweep() {
  const float pans[] = {90, 65, 115, 40, 140};
  const float tilts[] = {90, 70, 110};
  for (float t : tilts)
    for (float p : pans) { go(p, t); delay(900); }
  go(90, 90);
}

void setup() {
  Serial.begin(115200);
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  panServo.setPeriodHertz(50);
  tiltServo.setPeriodHertz(50);
  panServo.attach(PAN_PIN, 500, 2400);
  tiltServo.attach(TILT_PIN, 500, 2400);
  go(90, 90);
  Serial.println("Ready: a/d pan, w/s tilt, c centre, l <pan> <tilt>, t sweep");
}

void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim();
  s.toLowerCase();
  if (s.length() == 0) return;
  char c = s.charAt(0);
  float a = 0, b = 0;
  if (c == 'a') go(pan - 5, tilt);
  else if (c == 'd') go(pan + 5, tilt);
  else if (c == 'w') go(pan, tilt + 5);
  else if (c == 's') go(pan, tilt - 5);
  else if (c == 'c') go(90, 90);
  else if (c == 't') sweep();
  else if (c == 'l' && sscanf(s.c_str(), "l %f %f", &a, &b) == 2) go(a, b);
  else Serial.println("a/d pan, w/s tilt, c centre, l <pan> <tilt>, t sweep");
}
