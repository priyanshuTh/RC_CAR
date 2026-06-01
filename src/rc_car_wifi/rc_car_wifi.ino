/*
  RC CAR — WiFi control (ESP32 as its own hotspot)
  Board : Keyestudio ESP32 PLUS (KS5016)
  Shield: L293D v1 motor shield (MH Electronics blue board)
  Sensor: HC-SR04 ultrasonic on SG90 servo (front-mounted, glued to lid)

  HOW TO USE:
   1. Upload this sketch (ESP32 on USB, 9V on EXT_PWR, yellow jumper REMOVED).
   2. Open the Serial Monitor at 115200 baud to confirm the hotspot started.
   3. On your phone: WiFi settings -> connect to "RC_CAR" (password: 13561456).
      Your phone may warn "no internet" -- that is fine, stay connected.
   4. Open a browser and go to:   http://192.168.4.1
   5. Press and hold the arrow buttons to drive.
      Diagonal buttons (e.g. Forward + Left simultaneously) produce arc turns.

  MOTOR LAYOUT (looking down at the car from above):
    Front
    [ M4 ]  [ M3 ]    <- front-left, front-right
    [ M1 ]  [ M2 ]    <- rear-left,  rear-right
    Back

  LEFT  side = M4 + M1
  RIGHT side = M3 + M2

  CALIBRATION:
   - If a wheel spins the wrong way, set the matching INVERT_Mx to true.
   - If the car turns left when you press Right (or vice versa), swap the
     LEFT_* and RIGHT_* assignments in driveLeft() / driveRight().
*/

#include <WiFi.h>
#include <WebServer.h>

// WiFi hotspot credentials 
const char* AP_SSID = "RC_CAR";
const char* AP_PASS = "13561456";   // must be at least 8 characters

WebServer server(80);   // HTTP server listening on port 80

// 74HC595 shift-register pins (direction control)
// The motor shield uses a 74HC595 to set each motor's direction bits.
const int DIR_LATCH = 19;   // ST_CP (latch)
const int DIR_CLK   = 17;   // SH_CP (clock)
const int DIR_EN    = 14;   // Output-enable (active LOW → always LOW)
const int DIR_SER   = 12;   // DS    (serial data)

//Motor PWM speed pins 
const int PWM_M1 = 23;
const int PWM_M2 = 25;
const int PWM_M3 = 16;
const int PWM_M4 = 27;

// 74HC595 bit positions for each motor's A/B direction inputs 
// Each motor needs two bits: A=1,B=0 → forward  | A=0,B=1 → backward
const int M1_A = 2, M1_B = 3;
const int M2_A = 1, M2_B = 4;
const int M3_A = 5, M3_B = 7;
const int M4_A = 0, M4_B = 6;

//  Calibration: flip to true if that wheel spins the wrong direction
const bool INVERT_M1 = false;
const bool INVERT_M2 = false;
const bool INVERT_M3 = false;
const bool INVERT_M4 = false;

//  Speed settings (0 = stopped, 255 = full speed)
const int DRIVE_SPEED = 255;   // speed for straight driving and tank turns
const int TURN_SPEED  = 255;   // speed for on-the-spot left/right spin

// Inner-wheel speed for diagonal (arc) turns.
//   0        → inner wheels stop  → tightest curve (best on a weak 9 V battery)
//   80–130   → inner wheels creep → gentler, wider arc
const int INNER_SPEED = 0;

// Shift-register state byte 
uint8_t latch_state = 0;   // current value clocked into the 74HC595

// Clock one byte into the 74HC595 (MSB first) then latch it to the outputs
void latchTx() {
  digitalWrite(DIR_LATCH, LOW);
  for (int i = 0; i < 8; i++) {
    digitalWrite(DIR_CLK, LOW);
    digitalWrite(DIR_SER, (latch_state & (1 << (7 - i))) ? HIGH : LOW);
    digitalWrite(DIR_CLK, HIGH);
  }
  digitalWrite(DIR_LATCH, HIGH);
}

// Set or clear a single bit in latch_state (does NOT send it yet)
void setBit(int bit, bool on) {
  if (on) latch_state |=  (1 << bit);
  else    latch_state &= ~(1 << bit);
}

// Low-level motor driver 
// m     : motor number 1-4
// dir   : +1 = forward, -1 = backward, 0 = coast/stop
// speed : PWM duty cycle 0-255
void motor(int m, int dir, int speed) {
  int  a, b, pwm;
  bool invert = false;

  // Map motor number to its hardware bits and PWM pin
  switch (m) {
    case 1: a = M1_A; b = M1_B; pwm = PWM_M1; invert = INVERT_M1; break;
    case 2: a = M2_A; b = M2_B; pwm = PWM_M2; invert = INVERT_M2; break;
    case 3: a = M3_A; b = M3_B; pwm = PWM_M3; invert = INVERT_M3; break;
    case 4: a = M4_A; b = M4_B; pwm = PWM_M4; invert = INVERT_M4; break;
    default: return;
  }

  if (invert) dir = -dir;   // flip direction for physically reversed motors

  setBit(a, dir > 0);       // A=HIGH -  forward half
  setBit(b, dir < 0);       // B=HIGH -  backward half
  latchTx();                // push new direction bits to the shift register
  analogWrite(pwm, (dir == 0) ? 0 : speed);   // 0 PWM when coasting
}

// Side helpers
void driveLeft (int dir, int speed) { motor(4, dir, speed); motor(1, dir, speed); }
void driveRight(int dir, int speed) { motor(3, dir, speed); motor(2, dir, speed); }

// Straight forward -  both sides full speed ahead
void goForward()  { driveLeft( 1, DRIVE_SPEED); driveRight( 1, DRIVE_SPEED); }

// Straight backward -  both sides full speed in reverse
void goBackward() { driveLeft(-1, DRIVE_SPEED); driveRight(-1, DRIVE_SPEED); }

// On-the-spot spin left -  left side back, right side forward
void turnLeft()   { driveLeft(-1, TURN_SPEED);  driveRight( 1, TURN_SPEED);  }

// On-the-spot spin right - left side forward, right side back
void turnRight()  { driveLeft( 1, TURN_SPEED);  driveRight(-1, TURN_SPEED);  }

// Stop all motors
void stopAll()    { driveLeft( 0, 0);            driveRight( 0, 0);            }

// Arc (diagonal) turns
// One side runs at DRIVE_SPEED (outer), the other at INNER_SPEED/stop (inner).
//
// KEY RULE: the side you turn TOWARD is the INNER side, and it runs SLOWER.
//   To curve LEFT  - LEFT side slow  (inner), RIGHT side fast (outer).
//   To curve RIGHT - RIGHT side slow (inner), LEFT  side fast (outer).
// (Faster right wheels rotate the car counter-clockwise = leftward, and vice versa.)

void goForwardLeft()   { driveLeft( 1, INNER_SPEED); driveRight( 1, DRIVE_SPEED); }
//   LEFT inner (slow) + RIGHT outer (fast) → curves LEFT while driving forward

void goForwardRight()  { driveLeft( 1, DRIVE_SPEED); driveRight( 1, INNER_SPEED); }
//   RIGHT inner (slow) + LEFT outer (fast) → curves RIGHT while driving forward

void goBackwardLeft()  { driveLeft(-1, INNER_SPEED); driveRight(-1, DRIVE_SPEED); }
//   Mirror of forward-left, both sides reversing → backs toward the LEFT

void goBackwardRight() { driveLeft(-1, DRIVE_SPEED); driveRight(-1, INNER_SPEED); }
//   Mirror of forward-right, both sides reversing → backs toward the RIGHT

// Web page (touch-friendly d-pad, served once; buttons fire AJAX) 
const char PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<meta http-equiv="Cache-Control" content="no-store, no-cache, must-revalidate">
<meta http-equiv="Pragma" content="no-cache">
<title>RC Car</title>
<style>
  html,body{margin:0;height:100%;background:#111;color:#eee;font-family:sans-serif;
            -webkit-user-select:none;user-select:none;touch-action:none;overscroll-behavior:none;}
  h1{text-align:center;margin:14px 0;font-weight:400;letter-spacing:2px;}
  .pad{display:grid;grid-template-columns:repeat(3,1fr);gap:14px;
       padding:18px;max-width:480px;margin:0 auto;}
  .btn{aspect-ratio:1;border:2px solid #ffcc00;border-radius:18px;background:#222;
       color:#ffcc00;font-size:42px;display:flex;align-items:center;
       justify-content:center;touch-action:none;}
  .btn:active,.btn.active{background:#ffcc00;color:#111;}
  .empty{visibility:hidden;}
  .stop{border-color:#ff4444;color:#ff4444;}
  .stop:active{background:#ff4444;color:#111;}
</style></head><body>
<h1>RC CAR</h1>
<div class="pad">
  <div class="empty"></div>
  <div class="btn" id="F">&#9650;</div>
  <div class="empty"></div>
  <div class="btn" id="L">&#9664;</div>
  <div class="btn stop" id="S">&#9632;</div>
  <div class="btn" id="R">&#9654;</div>
  <div class="empty"></div>
  <div class="btn" id="B">&#9660;</div>
  <div class="empty"></div>
</div>
<script>
  // Multi-touch handler: tracks every finger independently,
  // then combines active buttons into a single drive command.
  const DIRS = ['F','B','L','R'];
  const state = {F:false, B:false, L:false, R:false};
  const touchMap = {};   // touch identifier -> button id
  let lastCmd = '';

  // Return the d-pad button id at screen coordinates (x,y), or null.
  function buttonAt(x, y) {
    const el = document.elementFromPoint(x, y);
    if (!el) return null;
    const btn = el.closest('.btn');
    if (!btn) return null;
    return DIRS.includes(btn.id) ? btn.id : null;
  }

  // Rebuild direction state from all active touches, send command if changed.
  function recompute() {
    DIRS.forEach(d => state[d] = false);
    Object.values(touchMap).forEach(b => { if (b) state[b] = true; });

    // Visual highlight
    DIRS.forEach(d => document.getElementById(d).classList.toggle('active', state[d]));

    // Conflicting opposite directions cancel each other out
    const f = state.F && !state.B;
    const b = state.B && !state.F;
    const l = state.L && !state.R;
    const r = state.R && !state.L;

    let cmd = 'S';
    if      (f && l) cmd = 'FL';
    else if (f && r) cmd = 'FR';
    else if (b && l) cmd = 'BL';
    else if (b && r) cmd = 'BR';
    else if (f)      cmd = 'F';
    else if (b)      cmd = 'B';
    else if (l)      cmd = 'L';
    else if (r)      cmd = 'R';

    if (cmd !== lastCmd) {
      lastCmd = cmd;
      fetch('/' + cmd).catch(() => {});   // fire-and-forget AJAX command
    }
  }

  // Touch events
  document.addEventListener('touchstart', e => {
    e.preventDefault();
    for (const t of e.changedTouches) touchMap[t.identifier] = buttonAt(t.clientX, t.clientY);
    recompute();
  }, {passive: false});

  document.addEventListener('touchmove', e => {
    e.preventDefault();
    for (const t of e.changedTouches) {
      if (t.identifier in touchMap) touchMap[t.identifier] = buttonAt(t.clientX, t.clientY);
    }
    recompute();
  }, {passive: false});

  function dropTouches(e) {
    e.preventDefault();
    for (const t of e.changedTouches) delete touchMap[t.identifier];
    recompute();
  }
  document.addEventListener('touchend',    dropTouches, {passive: false});
  document.addEventListener('touchcancel', dropTouches, {passive: false});

  // Mouse fallback for testing on a laptop
  document.addEventListener('mousedown', e => {
    const b = buttonAt(e.clientX, e.clientY);
    if (b) { touchMap['mouse'] = b; recompute(); }
  });
  document.addEventListener('mouseup', () => {
    if ('mouse' in touchMap) { delete touchMap['mouse']; recompute(); }
  });

  // Stop button clears everything immediately
  document.getElementById('S').addEventListener('click', () => {
    for (const k in touchMap) delete touchMap[k];
    recompute();
  });
</script></body></html>
)HTML";

// HTTP route handlers 
void handleRoot()     { server.send_P(200, "text/html", PAGE); }
void handleForward()  { goForward();       server.send(200, "text/plain", "F");  }
void handleBackward() { goBackward();      server.send(200, "text/plain", "B");  }
void handleLeft()     { turnLeft();        server.send(200, "text/plain", "L");  }
void handleRight()    { turnRight();       server.send(200, "text/plain", "R");  }
void handleStop()     { stopAll();         server.send(200, "text/plain", "S");  }
void handleFL()       { goForwardLeft();   server.send(200, "text/plain", "FL"); }
void handleFR()       { goForwardRight();  server.send(200, "text/plain", "FR"); }
void handleBL()       { goBackwardLeft();  server.send(200, "text/plain", "BL"); }
void handleBR()       { goBackwardRight(); server.send(200, "text/plain", "BR"); }

void setup() {
  Serial.begin(115200);

  // Configure shift register control pins
  pinMode(DIR_LATCH, OUTPUT);
  pinMode(DIR_CLK,   OUTPUT);
  pinMode(DIR_EN,    OUTPUT);
  pinMode(DIR_SER,   OUTPUT);

  // Configure PWM output pins for each motor
  pinMode(PWM_M1, OUTPUT);
  pinMode(PWM_M2, OUTPUT);
  pinMode(PWM_M3, OUTPUT);
  pinMode(PWM_M4, OUTPUT);

  // Enable the shift register outputs (active LOW)
  digitalWrite(DIR_EN, LOW);

  // Zero out the shift register and stop all motors
  latch_state = 0;
  latchTx();
  stopAll();

  // Start the WiFi access point (hotspot)
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.println();
  Serial.print("Hotspot SSID : "); Serial.println(AP_SSID);
  Serial.print("Password     : "); Serial.println(AP_PASS);
  Serial.print("Open browser : http://");
  Serial.println(WiFi.softAPIP());

  // Register URL routes
  server.on("/",   handleRoot);
  server.on("/F",  handleForward);
  server.on("/B",  handleBackward);
  server.on("/L",  handleLeft);
  server.on("/R",  handleRight);
  server.on("/S",  handleStop);
  server.on("/FL", handleFL);
  server.on("/FR", handleFR);
  server.on("/BL", handleBL);
  server.on("/BR", handleBR);

  server.begin();
  Serial.println("HTTP server started");
}

void loop() {
  server.handleClient();   // process incoming HTTP requests
}
