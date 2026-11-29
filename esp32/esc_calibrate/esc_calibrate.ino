/*
 * PMR - ESC calibration helper (use ONLY if the motors do not move in motor_test)
 * ----------------------------------------------------------------------------
 * A brushed ESC like the Hobbywing QuicRun 1060 has to learn three signals once:
 * neutral, full throttle and full brake/reverse. This sketch sends those signals
 * to BOTH ESCs (GPIO 25 and 26) when you type a key, so you can follow the
 * "throttle range setup" steps in the ESC's own manual (they use the SET button
 * on the ESC and its LED). Do the steps with the MOTORS CLEAR OF THE GROUND.
 *
 * Serial Monitor: 115200 baud, line ending = Newline.
 *   n  -> neutral        1500 us
 *   h  -> full throttle  2000 us
 *   l  -> full brake     1000 us
 * The signal is held until you send another key. Always finish on "n".
 *
 * Typical flow (check your manual for the exact LED/button steps):
 *   1. ESC switched OFF, send "n".
 *   2. Hold the ESC's SET button, switch the ESC ON, release as the manual says.
 *   3. With "n" sent, press SET once (neutral stored).
 *   4. Send "h", press SET once (full throttle stored).
 *   5. Send "l", press SET once (full brake stored).
 *   6. Send "n" and wait for the ESC to confirm (motor beeps / LED).
 */

#include <ESP32Servo.h>

Servo escLeft;
Servo escRight;

void both(int us) {
  escLeft.writeMicroseconds(us);
  escRight.writeMicroseconds(us);
  Serial.printf("sending %d us to both ESCs\n", us);
}

void setup() {
  Serial.begin(115200);
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  escLeft.attach(25, 1000, 2000);
  escRight.attach(26, 1000, 2000);
  both(1500);
  Serial.println("Ready. n = neutral, h = full throttle, l = full brake");
}

void loop() {
  if (!Serial.available()) return;
  char c = tolower(Serial.read());
  if (c == 'n') both(1500);
  else if (c == 'h') both(2000);
  else if (c == 'l') both(1000);
}
