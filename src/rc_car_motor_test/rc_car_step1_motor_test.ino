/*
  RC CAR — STEP 1: Motor test
  Board : Keyestudio ESP32 PLUS (KS5016)  [uses WeMos D1 R32 pin mapping]
  Shield: L293D "Adafruit Motor Shield v1" type (74HC595 + L293D)

  GOAL: all 4 motors go FORWARD 2s -> STOP 1s -> BACKWARD 2s -> STOP 1s, repeat.
  No external library needed for the motors.

  POWER FOR THIS TEST:
   - Flash/run the ESP32 over USB.
   - 9V battery on the shield's EXT_PWR screw terminal (this powers the motors).
   - REMOVE the yellow power jumper on the shield so USB and 9V don't fight.
*/

// ---- 74HC595 direction-control pins (ESP32 GPIO) ----
const int DIR_LATCH = 19;  // shield D12
const int DIR_CLK   = 17;  // shield D4
const int DIR_EN    = 14;  // shield D7  (active-LOW: must be LOW to enable outputs)
const int DIR_SER   = 12;  // shield D8  (GPIO12 = boot strapping pin, see notes)

// ---- Motor speed (PWM) pins (ESP32 GPIO) ----
const int PWM_M1 = 23;  // shield D11
const int PWM_M2 = 25;  // shield D3
const int PWM_M3 = 16;  // shield D5
const int PWM_M4 = 27;  // shield D6

// ---- 74HC595 bit positions per motor (fixed by the v1 shield design) ----
const int M1_A = 2, M1_B = 3;
const int M2_A = 1, M2_B = 4;
const int M3_A = 5, M3_B = 7;
const int M4_A = 0, M4_B = 6;

uint8_t latch_state = 0;  // current direction byte held in the 595

// Shift the direction byte out to the 74HC595 (MSB first)
void latchTx() {
  digitalWrite(DIR_LATCH, LOW);
  for (int i = 0; i < 8; i++) {
    digitalWrite(DIR_CLK, LOW);
    digitalWrite(DIR_SER, (latch_state & (1 << (7 - i))) ? HIGH : LOW);
    digitalWrite(DIR_CLK, HIGH);
  }
  digitalWrite(DIR_LATCH, HIGH);
}

void setBit(int bit, bool on) {
  if (on) latch_state |=  (1 << bit);
  else    latch_state &= ~(1 << bit);
}

// m = 1..4, dir = 1 (forward) / -1 (backward) / 0 (stop), speed = 0..255
void motor(int m, int dir, int speed) {
  int a, b, pwm;
  switch (m) {
    case 1: a = M1_A; b = M1_B; pwm = PWM_M1; break;
    case 2: a = M2_A; b = M2_B; pwm = PWM_M2; break;
    case 3: a = M3_A; b = M3_B; pwm = PWM_M3; break;
    case 4: a = M4_A; b = M4_B; pwm = PWM_M4; break;
    default: return;
  }
  setBit(a, dir > 0);
  setBit(b, dir < 0);
  latchTx();
  analogWrite(pwm, dir == 0 ? 0 : speed);
}

void allMotors(int dir, int speed) {
  for (int m = 1; m <= 4; m++) motor(m, dir, speed);
}

void setup() {
  pinMode(DIR_LATCH, OUTPUT);
  pinMode(DIR_CLK,   OUTPUT);
  pinMode(DIR_EN,    OUTPUT);
  pinMode(DIR_SER,   OUTPUT);
  pinMode(PWM_M1, OUTPUT);
  pinMode(PWM_M2, OUTPUT);
  pinMode(PWM_M3, OUTPUT);
  pinMode(PWM_M4, OUTPUT);

  digitalWrite(DIR_EN, LOW);  // enable the 595 outputs
  latch_state = 0;
  latchTx();
}

void loop() {
  allMotors(1, 200);   // forward
  delay(2000);
  allMotors(0, 0);     // stop
  delay(1000);
  allMotors(-1, 200);  // backward
  delay(2000);
  allMotors(0, 0);     // stop
  delay(1000);
}
