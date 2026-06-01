/*
  MOTOR ID TEST — find out which physical wheel each M1..M4 terminal drives.
  Board : Keyestudio ESP32 PLUS (KS5016)
  Shield: L293D v1 motor shield (MH Electronics)

  WHY: Your car turns badly because the code's LEFT/RIGHT motor grouping does
  not match how the motors are actually plugged into the shield. This sketch
  spins each motor on its own so you can see which wheel is which.

  HOW TO USE:
   1. Prop the car up so all four wheels are OFF the ground and can spin freely.
   2. Upload this sketch (9V on EXT_PWR, yellow jumper REMOVED — same as normal).
   3. Open the Serial Monitor at 115200 baud.
   4. It runs M1, then M2, then M3, then M4 — each FORWARD for 2 seconds —
      printing the motor name as it starts. Watch which wheel turns for each.
   5. Write down the mapping, for example:
         M1 -> back-left
         M2 -> back-right
         M3 -> front-right
         M4 -> front-left
      ALSO note any wheel that spins BACKWARD instead of forward — we can
      invert those in the main sketch.
   The test loops forever, so you can watch it a few times to be sure.

   (No WiFi here — this sketch is only for identifying the wiring.)
*/

#include <Arduino.h>

// ── 74HC595 shift-register pins (identical to the main sketch) ───────────────
const int DIR_LATCH = 19;   // latch
const int DIR_CLK   = 17;   // clock
const int DIR_EN    = 14;   // output-enable (active LOW)
const int DIR_SER   = 12;   // serial data

// ── Motor PWM (speed) pins ────────────────────────────────────────────────────
const int PWM_M1 = 23;
const int PWM_M2 = 25;
const int PWM_M3 = 16;
const int PWM_M4 = 27;

// ── 74HC595 direction bits for each motor (A=forward half, B=backward half) ──
const int M1_A = 2, M1_B = 3;
const int M2_A = 1, M2_B = 4;
const int M3_A = 5, M3_B = 7;
const int M4_A = 0, M4_B = 6;

uint8_t latch_state = 0;   // current byte held in the shift register

// Clock the current byte into the 74HC595 (MSB first), then latch to outputs.
void latchTx() {
  digitalWrite(DIR_LATCH, LOW);
  for (int i = 0; i < 8; i++) {
    digitalWrite(DIR_CLK, LOW);
    digitalWrite(DIR_SER, (latch_state & (1 << (7 - i))) ? HIGH : LOW);
    digitalWrite(DIR_CLK, HIGH);
  }
  digitalWrite(DIR_LATCH, HIGH);
}

// Set or clear a single bit in latch_state (does not transmit yet).
void setBit(int bit, bool on) {
  if (on) latch_state |=  (1 << bit);
  else    latch_state &= ~(1 << bit);
}

// Drive one motor: dir = +1 forward, -1 backward, 0 stop. speed = 0..255.
void motor(int m, int dir, int speed) {
  int a, b, pwm;
  switch (m) {
    case 1: a = M1_A; b = M1_B; pwm = PWM_M1; break;
    case 2: a = M2_A; b = M2_B; pwm = PWM_M2; break;
    case 3: a = M3_A; b = M3_B; pwm = PWM_M3; break;
    case 4: a = M4_A; b = M4_B; pwm = PWM_M4; break;
    default: return;
  }
  setBit(a, dir > 0);                       // A high → forward
  setBit(b, dir < 0);                       // B high → backward
  latchTx();                                // push direction bits out
  analogWrite(pwm, dir == 0 ? 0 : speed);   // 0 PWM when stopped
}

// Stop every motor.
void allStop() {
  for (int m = 1; m <= 4; m++) motor(m, 0, 0);
}

void setup() {
  Serial.begin(115200);

  // Configure all control + PWM pins as outputs
  pinMode(DIR_LATCH, OUTPUT);
  pinMode(DIR_CLK,   OUTPUT);
  pinMode(DIR_EN,    OUTPUT);
  pinMode(DIR_SER,   OUTPUT);
  pinMode(PWM_M1, OUTPUT); pinMode(PWM_M2, OUTPUT);
  pinMode(PWM_M3, OUTPUT); pinMode(PWM_M4, OUTPUT);

  digitalWrite(DIR_EN, LOW);   // enable the shift-register outputs
  latch_state = 0; latchTx();  // clear all direction bits
  allStop();

  Serial.println();
  Serial.println("MOTOR ID TEST — watch which wheel spins for each label.");
  Serial.println("Make sure all four wheels are propped OFF the ground first!");
}

void loop() {
  for (int m = 1; m <= 4; m++) {
    Serial.print("Running M"); Serial.print(m);
    Serial.println("  (FORWARD, 2s) — which wheel is turning? forward or backward?");
    motor(m, 1, 255);   // run just this motor, forward, full speed
    delay(2000);
    allStop();
    delay(1000);        // 1-second gap so motors are easy to tell apart
  }
  Serial.println("---- cycle complete, repeating ----");
  Serial.println();
}
