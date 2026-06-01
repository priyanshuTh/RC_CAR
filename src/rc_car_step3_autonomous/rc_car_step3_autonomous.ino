/*
  RC CAR — STEP 3: Autonomous obstacle avoidance
  Board : Keyestudio ESP32 PLUS (KS5016)
  Shield: L293D v1 motor shield  (M2+M3 = LEFT side, M1+M4 = RIGHT side)

  WIRING SUMMARY
   Servo (SG90)    -> plug 3-pin connector into shield's SERVO_2 header
                      (S = signal, V = 5V, G = GND)
   HC-SR04 VCC     -> 3V3      (NOT 5V - protects the ESP32 from 5V on Echo)
   HC-SR04 GND     -> GND
   HC-SR04 Trig    -> D2       (= GPIO26)
   HC-SR04 Echo    -> D13      (= GPIO18)

  POWER
   USB on ESP32 for upload.
   9V on EXT_PWR for motors. Yellow shield jumper REMOVED.

  LIBRARY
   Install "ESP32Servo" via Tools -> Manage Libraries.

  HOW TO USE THIS SKETCH
   - First upload with TEST_MODE = true:
       Motors stay OFF.
       Servo sweeps between left/right/center.
       Serial Monitor (115200 baud) prints distance readings.
       Wave your hand in front of the sensor — numbers should drop.
   - When happy, change TEST_MODE to false and re-upload.
       Car will drive forward, stop when something is closer than
       OBSTACLE_CM, look left + right, turn toward the clearer side,
       and continue.
*/

#include <ESP32Servo.h>

// =====================================================
//  MODE SWITCH — set this false once the test passes
// =====================================================
const bool TEST_MODE = true;

// =====================================================
//  Motor pins (same as before)
// =====================================================
const int DIR_LATCH = 19;
const int DIR_CLK   = 17;
const int DIR_EN    = 14;
const int DIR_SER   = 12;
const int PWM_M1 = 23;
const int PWM_M2 = 25;
const int PWM_M3 = 16;
const int PWM_M4 = 27;
const int M1_A = 2, M1_B = 3;
const int M2_A = 1, M2_B = 4;
const int M3_A = 5, M3_B = 7;
const int M4_A = 0, M4_B = 6;

const bool INVERT_M1 = false;
const bool INVERT_M2 = false;
const bool INVERT_M3 = false;
const bool INVERT_M4 = false;

const int DRIVE_SPEED = 220;
const int TURN_SPEED  = 220;

// =====================================================
//  Sensor & servo
// =====================================================
const int TRIG_PIN  = 26;   // D2 on shield silkscreen
const int ECHO_PIN  = 18;   // D13 on shield silkscreen
const int SERVO_PIN = 13;   // SERVO_2 header on shield

// =====================================================
//  Behavior tuning  (tweak after first run)
// =====================================================
const int  OBSTACLE_CM     = 25;   // react when something is closer than this
const int  LOOK_CENTER     = 90;   // servo angle: straight ahead
const int  LOOK_LEFT       = 150;  // servo angle: look left
const int  LOOK_RIGHT      = 30;   // servo angle: look right
const int  SERVO_SETTLE_MS = 300;  // wait for servo to physically reach target
const int  BACKUP_TIME_MS  = 250;  // tiny reverse before turning
const int  TURN_TIME_MS    = 400;  // how long to pivot when avoiding

// =====================================================
//  Motor helper functions (same as before)
// =====================================================
Servo head;
uint8_t latch_state = 0;

void latchTx() {
  digitalWrite(DIR_LATCH, LOW);
  for (int i = 0; i < 8; i++) {
    digitalWrite(DIR_CLK, LOW);
    digitalWrite(DIR_SER, (latch_state & (1 << (7 - i))) ? HIGH : LOW);
    digitalWrite(DIR_CLK, HIGH);
  }
  digitalWrite(DIR_LATCH, HIGH);
}
void setBit(int b, bool on) { if (on) latch_state |= (1 << b); else latch_state &= ~(1 << b); }

void motor(int m, int dir, int speed) {
  int a, b, pwm; bool invert = false;
  switch (m) {
    case 1: a = M1_A; b = M1_B; pwm = PWM_M1; invert = INVERT_M1; break;
    case 2: a = M2_A; b = M2_B; pwm = PWM_M2; invert = INVERT_M2; break;
    case 3: a = M3_A; b = M3_B; pwm = PWM_M3; invert = INVERT_M3; break;
    case 4: a = M4_A; b = M4_B; pwm = PWM_M4; invert = INVERT_M4; break;
    default: return;
  }
  if (invert) dir = -dir;
  setBit(a, dir > 0);
  setBit(b, dir < 0);
  latchTx();
  analogWrite(pwm, dir == 0 ? 0 : speed);
}

void driveLeft(int dir, int speed)  { motor(2, dir, speed); motor(3, dir, speed); }
void driveRight(int dir, int speed) { motor(1, dir, speed); motor(4, dir, speed); }

void goForward()  { if (TEST_MODE) return; driveLeft( 1, DRIVE_SPEED); driveRight( 1, DRIVE_SPEED); }
void goBackward() { if (TEST_MODE) return; driveLeft(-1, DRIVE_SPEED); driveRight(-1, DRIVE_SPEED); }
void turnLeft()   { if (TEST_MODE) return; driveLeft(-1, TURN_SPEED);  driveRight( 1, TURN_SPEED);  }
void turnRight()  { if (TEST_MODE) return; driveLeft( 1, TURN_SPEED);  driveRight(-1, TURN_SPEED);  }
void stopAll()    { driveLeft(0, 0); driveRight(0, 0); }

// =====================================================
//  Ultrasonic distance (cm). Returns 999 on no echo.
// =====================================================
int readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000UL);
  if (duration == 0) return 999;
  return (int)(duration * 0.0343f / 2.0f);
}

int lookAt(int angle) {
  head.write(angle);
  delay(SERVO_SETTLE_MS);
  int d = readDistanceCm();
  Serial.print("  angle ");
  Serial.print(angle);
  Serial.print(" -> ");
  Serial.print(d);
  Serial.println(" cm");
  return d;
}

// =====================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  // Motor pins
  pinMode(DIR_LATCH, OUTPUT);
  pinMode(DIR_CLK,   OUTPUT);
  pinMode(DIR_EN,    OUTPUT);
  pinMode(DIR_SER,   OUTPUT);
  pinMode(PWM_M1, OUTPUT); pinMode(PWM_M2, OUTPUT);
  pinMode(PWM_M3, OUTPUT); pinMode(PWM_M4, OUTPUT);
  digitalWrite(DIR_EN, LOW);
  latch_state = 0; latchTx();
  stopAll();

  // Sensor pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // Servo (ESP32Servo needs timer setup)
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  head.setPeriodHertz(50);
  head.attach(SERVO_PIN, 500, 2400);
  head.write(LOOK_CENTER);
  delay(700);

  Serial.println();
  if (TEST_MODE) {
    Serial.println("=== TEST MODE: motors disabled ===");
    Serial.println("Servo will sweep. Wave your hand in front of the sensor.");
    Serial.println("Numbers should drop when something is close.");
  } else {
    Serial.println("=== AUTONOMOUS MODE ===");
    Serial.println("Driving in 3 seconds, put the car on the floor!");
    delay(3000);
  }
}

void loop() {
  // ------- TEST MODE: sweep + print only ----------
  if (TEST_MODE) {
    for (int a = LOOK_RIGHT; a <= LOOK_LEFT; a += 30) lookAt(a);
    for (int a = LOOK_LEFT; a >= LOOK_RIGHT; a -= 30) lookAt(a);
    return;
  }

  // ------- AUTONOMOUS DRIVING ---------------------
  int d = readDistanceCm();
  Serial.print("Ahead: "); Serial.print(d); Serial.println(" cm");

  if (d > OBSTACLE_CM) {
    goForward();
  } else {
    // Obstacle detected
    stopAll();
    delay(150);

    // Back off a little
    goBackward();
    delay(BACKUP_TIME_MS);
    stopAll();
    delay(150);

    // Look both ways
    Serial.println("Looking around...");
    int rDist = lookAt(LOOK_RIGHT);
    int lDist = lookAt(LOOK_LEFT);
    head.write(LOOK_CENTER);
    delay(SERVO_SETTLE_MS);

    if (rDist < OBSTACLE_CM && lDist < OBSTACLE_CM) {
      Serial.println("Boxed in -> U-turn");
      turnRight();
      delay(TURN_TIME_MS * 2);
    } else if (lDist > rDist) {
      Serial.println("Going LEFT");
      turnLeft();
      delay(TURN_TIME_MS);
    } else {
      Serial.println("Going RIGHT");
      turnRight();
      delay(TURN_TIME_MS);
    }
    stopAll();
    delay(100);
  }
  delay(60);
}
