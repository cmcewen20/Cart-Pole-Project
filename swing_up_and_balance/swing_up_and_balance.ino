#include <AccelStepper.h>

// ---------------- Pins ----------------
const int STEP_PIN   = 9;
const int DIR_PIN    = 7;
const int POLE_ENC_A = 10;
const int POLE_ENC_B = 11;

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

// max v6000 and a 15000, run c60 to test: setup values and speeds
float speedSps   = 6000;     // steps/s      (~0.19 m/s)
float accelSps2  = 150000;   // steps/s^2    (~4.7 m/s^2)
float stepsPerMm = 31.83;
int   cycles     = 3;

// ---------------- Pendulum settings (all live-adjustable) ----------------
const long COUNTS_PER_REV = 2400;   // 600 P/R x 4
int   angleSign  = -1;
float poleLenMm  = 200;     // effective length (2/3 of a uniform pole's length)
float railMm     = 120;     // rail limit from start position

// Swing-up
float Ksw  = 40.0;          // energy gain - high so the pump stays saturated near the top
float Eoff = 0.08;          // energy target slightly ABOVE upright to beat friction losses
float Kc   = 3.0;           // keep cart centred during swing
float Kcv  = 2.0;           //   ... and damp its speed
const float RAIL_SOFT = 0.85;  // start braking at this fraction of the rail
float pumpFrac = 0.7;       // NEW: swing-up uses this fraction of max accel (S) - stops stalling
const float S_HYST = 0.3;   // NEW: rad/s - don't flip pump direction below this pole speed

// Catch (swing-up -> balance handoff)
// E is normalised: -1 = hanging still, 0 = exactly enough to reach upright.
float catchDeg  = 12.0;     // must be within this many degrees of upright      (A)
float catchEmin = -0.03;    // ...with at least this much energy (not too low)  (Q)
float catchEmax = 0.20;     // ...and no more than this (not flying through)    (U)
const float DROP_DEG = 35.0;

// Balance
float Kth  = 40.0;          // angle gain
float Kdth = 5.0;           // angle-rate gain
float Kx   = 1.0;           // cart position gain
float Kv   = 1.5;           // cart velocity gain

const unsigned long CONTROL_PERIOD_US = 5000;   // 200 Hz
const float DT = CONTROL_PERIOD_US / 1e6;
const float RATE_FILTER = 0.5;
const unsigned long PRINT_MS = 250;

// ---------------- Encoder ----------------
volatile long encoderCount = 0;
volatile uint8_t lastEncState = 0;

const int8_t QUAD_TABLE[16] = {
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};

void encoderISR() {
  uint8_t state = (digitalRead(POLE_ENC_A) << 1) | digitalRead(POLE_ENC_B);
  encoderCount += QUAD_TABLE[(lastEncState << 2) | state];
  lastEncState = state;
}

long readEncoder() {
  noInterrupts();
  long c = encoderCount;
  interrupts();
  return c;
}

void zeroEncoder() {
  noInterrupts();
  encoderCount = 0;
  interrupts();
}

// Angle from upright, radians. 0 = straight up, +/-pi = hanging down.
float poleAngleFromUpright() {
  long c = readEncoder() - COUNTS_PER_REV / 2;
  c %= COUNTS_PER_REV;
  if (c > COUNTS_PER_REV / 2)   c -= COUNTS_PER_REV;
  if (c <= -COUNTS_PER_REV / 2) c += COUNTS_PER_REV;
  return angleSign * c * 2.0 * PI / COUNTS_PER_REV;
}

// Angle from hanging straight down, degrees. 0 = hanging.
float angleFromDownDeg() {
  long c = readEncoder() % COUNTS_PER_REV;
  if (c > COUNTS_PER_REV / 2)   c -= COUNTS_PER_REV;
  if (c <= -COUNTS_PER_REV / 2) c += COUNTS_PER_REV;
  return angleSign * c * 360.0 / COUNTS_PER_REV;
}

// ---------------- Swing amplitude measurement (jog moves) ----------------
float swingMaxPos = 0, swingMaxNeg = 0;
unsigned long swingWatchMs = 1500;

void resetSwing() { swingMaxPos = 0; swingMaxNeg = 0; }
void trackSwing() {
  float a = angleFromDownDeg();
  if (a > swingMaxPos) swingMaxPos = a;
  if (a < swingMaxNeg) swingMaxNeg = a;
}

// ======================= JOG / TEST =======================

void printStatus() {
  Serial.print("v = "); Serial.print(speedSps, 0); Serial.print(" steps/s (");
  Serial.print(speedSps / stepsPerMm / 1000.0, 3); Serial.println(" m/s)");
  Serial.print("a = "); Serial.print(accelSps2, 0); Serial.print(" steps/s^2 (");
  Serial.print(accelSps2 / stepsPerMm / 1000.0, 2); Serial.println(" m/s^2)");
  Serial.print("k = "); Serial.print(stepsPerMm, 2); Serial.print(" steps/mm   n = ");
  Serial.println(cycles);
  Serial.print("Position: "); Serial.print(stepper.currentPosition() / stepsPerMm, 1);
  Serial.println(" mm from home");
  Serial.print("Pole: "); Serial.print(degrees(poleAngleFromUpright()), 1);
  Serial.print(" deg from upright   angle sign = "); Serial.println(angleSign);
  Serial.print("L = "); Serial.print(poleLenMm, 0); Serial.print(" mm   R = ");
  Serial.print(railMm, 0); Serial.println(" mm");
  Serial.print("Swing:   K = "); Serial.print(Ksw); Serial.print("  E = "); Serial.print(Eoff, 3);
  Serial.print("  C = "); Serial.print(Kc); Serial.print("  G = "); Serial.println(Kcv);
  Serial.print("Pump:    S = "); Serial.print(pumpFrac, 2);                       // NEW
  Serial.print("  ("); Serial.print(pumpFrac * accelSps2 / stepsPerMm / 1000.0, 2); // NEW
  Serial.println(" m/s^2 during swing-up)");                                         // NEW
  Serial.print("Catch:   A = "); Serial.print(catchDeg, 1); Serial.print(" deg  Q = ");
  Serial.print(catchEmin, 3); Serial.print("  U = "); Serial.println(catchEmax, 3);
  Serial.print("Balance: P = "); Serial.print(Kth); Serial.print("  D = "); Serial.print(Kdth);
  Serial.print("  X = "); Serial.print(Kx); Serial.print("  V = "); Serial.println(Kv);
}

void hardStop(const char *reason) {
  stepper.setSpeed(0);
  stepper.setCurrentPosition(stepper.currentPosition());
  while (Serial.available()) Serial.read();
  Serial.print(">> STOPPED: "); Serial.println(reason);
}

bool goTo(long target) {
  if (target == stepper.currentPosition()) return true;
  digitalWrite(DIR_PIN, target > stepper.currentPosition() ? HIGH : LOW);
  delayMicroseconds(5);

  stepper.setMaxSpeed(speedSps);
  stepper.setAcceleration(accelSps2);
  stepper.moveTo(target);

  unsigned long lastCheck = millis();
  while (stepper.distanceToGo() != 0) {
    stepper.run();
    trackSwing();
    if (millis() - lastCheck >= 20) {
      lastCheck = millis();
      if (Serial.available()) { hardStop("user"); return false; }
    }
  }
  return true;
}

bool moveBy(long steps) {
  Serial.print("Moving "); Serial.print(steps); Serial.print(" steps (");
  Serial.print(steps / stepsPerMm, 1); Serial.println(" mm)...");
  float startAngle = angleFromDownDeg();
  resetSwing();
  bool ok = goTo(stepper.currentPosition() + steps);
  if (ok) Serial.print("Done. ");
  Serial.print("Position: "); Serial.print(stepper.currentPosition() / stepsPerMm, 1);
  Serial.println(" mm from home");

  unsigned long t0 = millis();
  while (millis() - t0 < swingWatchMs) {
    trackSwing();
    if (Serial.available()) { while (Serial.available()) Serial.read(); break; }
  }
  float amp = max(swingMaxPos, -swingMaxNeg);
  Serial.print("Max swing amplitude: "); Serial.print(amp, 1); Serial.println(" deg");
  Serial.print("   (+side "); Serial.print(swingMaxPos, 1);
  Serial.print(" / -side "); Serial.print(swingMaxNeg, 1);
  Serial.print(" deg, started at "); Serial.print(startAngle, 1); Serial.println(" deg)");
  if (fabs(startAngle) > 2.0)
    Serial.println("   Note: pole wasn't hanging still at the start - let it settle (or send e) for a clean reading.");

  return ok;
}

void runCycles(float mm) {
  long start = stepper.currentPosition();
  long t = lround(mm * stepsPerMm);
  Serial.print("Cycling +/-"); Serial.print(mm, 1); Serial.print(" mm x ");
  Serial.print(cycles); Serial.println(" (any key to stop)");
  if (speedSps * speedSps / accelSps2 > 2.0 * t) {
    Serial.print("Note: too short to reach full speed, peak ~");
    Serial.print(sqrt(accelSps2 * 2.0 * t), 0); Serial.println(" steps/s");
  }
  for (int i = 0; i < cycles; i++) {
    if (!goTo(start + t)) return;
    if (!goTo(start - t)) return;
  }
  if (!goTo(start)) return;
  Serial.println("Done - did it stop exactly where it started?");
}

// ================= PENDULUM SWING-UP + BALANCE =================

int lastDir = 0;

void setCartSpeed(float vMps) {
  float sps = vMps * 1000.0 * stepsPerMm;
  int dir = (sps > 0) ? 1 : (sps < 0 ? -1 : 0);
  if (dir != 0 && dir != lastDir) {
    digitalWrite(DIR_PIN, dir > 0 ? HIGH : LOW);
    delayMicroseconds(2);
    lastDir = dir;
  }
  stepper.setSpeed(sps);
}

void pendulumMode(bool doSwing) {
  const float g = 9.81;
  float L     = poleLenMm / 1000.0;
  float vMax  = speedSps  / stepsPerMm / 1000.0;
  float aMax  = accelSps2 / stepsPerMm / 1000.0;
  float rail  = railMm / 1000.0;
  long  center = stepper.currentPosition();

  stepper.setMaxSpeed(speedSps * 1.1);
  float cartVel = 0, thetaDot = 0;
  float prevTheta = poleAngleFromUpright();
  bool  balancing = false;
  bool  passReported = false;   // one "pass:" message per trip through the catch zone
  float sPump = 1.0;            // NEW: remembered pump direction (for hysteresis)
  lastDir = 0;

  Serial.println(doSwing ? ">> SWING-UP started (any key to stop)"
                         : ">> BALANCE mode: lift the pole to upright (any key to stop)");

  unsigned long lastCtl = micros(), lastChk = millis(), lastPrint = millis();
  float E = 0;
  float peakFromDown = 0;

  while (true) {
    stepper.runSpeed();

    if (micros() - lastCtl >= CONTROL_PERIOD_US) {
      lastCtl += CONTROL_PERIOD_US;

      // 1. read pendulum
      float th = poleAngleFromUpright();
      float d = th - prevTheta;
      if (d >  PI) d -= 2 * PI;
      if (d < -PI) d += 2 * PI;
      thetaDot = RATE_FILTER * (d / DT) + (1.0 - RATE_FILTER) * thetaDot;
      prevTheta = th;
      float x = (stepper.currentPosition() - center) / stepsPerMm / 1000.0;

      stepper.runSpeed();

      if (fabs(x) > rail) { hardStop("rail limit"); return; }

      float fromDown = 180.0 - fabs(degrees(th));
      if (fromDown > peakFromDown) peakFromDown = fromDown;

      // normalised energy: -1 hanging still, 0 at upright with zero speed
      E = (0.5 * L * thetaDot * thetaDot + g * (cos(th) - 1.0)) / (2.0 * g);

      stepper.runSpeed();

      // ---- catch logic ----
      bool inZone = fabs(th) < radians(catchDeg);
      if (!inZone) passReported = false;

      if (!balancing && inZone) {
        bool approaching = (th * thetaDot) <= 0;          // heading toward upright
        bool eOk = (E >= catchEmin) && (E <= catchEmax);
        if (!doSwing || (eOk && approaching)) {
          balancing = true;
          Serial.print(">> CAUGHT at "); Serial.print(degrees(th), 1);
          Serial.print(" deg  E:"); Serial.println(E, 3);
        } else if (!passReported) {
          passReported = true;
          Serial.print("pass: "); Serial.print(degrees(th), 1);
          Serial.print(" deg  E:"); Serial.print(E, 3);
          if (E < catchEmin)      Serial.println("  (too LOW - raise E or K, or lower Q)");
          else if (E > catchEmax) Serial.println("  (too FAST - lower E, or raise U)");
          else                    Serial.println("  (moving away)");
        }
      }
      if (balancing && fabs(th) > radians(DROP_DEG)) {
        if (doSwing) { balancing = false; Serial.println(">> Lost it - swinging again"); }
        else         { hardStop("pole fell"); return; }
      }

      // 2. choose cart acceleration
      float acc = 0;
      if (balancing) {
        acc = Kth * th + Kdth * thetaDot + Kx * x + Kv * cartVel;
      } else if (doSwing) {
        // NEW: only flip pump direction when the pole is clearly moving (stops chatter)
        if (fabs(thetaDot) > S_HYST) sPump = (thetaDot * cos(th) >= 0) ? 1.0 : -1.0;  // NEW
        float s = sPump;                                                                // NEW (was the direct sign calc)
        acc = Ksw * (E - Eoff) * s - Kc * x - Kcv * cartVel;

        float aPump = pumpFrac * aMax;               // NEW: gentler limit while pumping
        acc = constrain(acc, -aPump, aPump);         // NEW

        if (fabs(x) > RAIL_SOFT * rail && x * cartVel > 0) {
          acc = (cartVel > 0) ? -aMax : aMax;
        }
      } else {
        acc = 0; cartVel = 0;
      }

      // 3. limit, integrate, send to motor
      acc = constrain(acc, -aMax, aMax);
      cartVel += acc * DT;
      cartVel = constrain(cartVel, -vMax, vMax);
      setCartSpeed(cartVel);
    }

    if (millis() - lastChk >= 20) {
      lastChk = millis();
      if (Serial.available()) { hardStop("user"); return; }
    }

    if (millis() - lastPrint >= PRINT_MS) {
      lastPrint = millis();
      Serial.print(balancing ? "BAL " : (doSwing ? "SWG " : "WAIT "));
      Serial.print(degrees(prevTheta), 0);
      Serial.print(" x:");
      Serial.print((stepper.currentPosition() - center) / stepsPerMm, 0);
      Serial.print(" E:"); Serial.print(E, 2);
      Serial.print(" pk:"); Serial.println(peakFromDown, 0);
    }
  }
}

// ==========================================================

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(1500);

  pinMode(POLE_ENC_A, INPUT_PULLUP);
  pinMode(POLE_ENC_B, INPUT_PULLUP);
  lastEncState = (digitalRead(POLE_ENC_A) << 1) | digitalRead(POLE_ENC_B);
  attachInterrupt(digitalPinToInterrupt(POLE_ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(POLE_ENC_B), encoderISR, CHANGE);
  zeroEncoder();

  pinMode(DIR_PIN, OUTPUT);
  stepper.setMinPulseWidth(3);
  stepper.setCurrentPosition(0);

  Serial.println("Cart tool ready.");
  Serial.println("Jog:      f b c h z v a n k W");
  Serial.println("Pendulum: e w B i L R");
  Serial.println("Swing:    K (gain) E (energy target) C (centre) G (cart damping)");
  Serial.println("Pump:     S (fraction of max accel during swing-up, 0-1)");   // NEW
  Serial.println("Catch:    A (angle deg) Q (min E) U (max E)");
  Serial.println("Balance:  P D X V");
  Serial.println("Any key + Enter = STOP.  ? = status");
  printStatus();
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  char c = line.charAt(0);
  float val = line.substring(1).toFloat();

  // ---- jog / test ----
  if      (c == 'f' && val > 0) moveBy(lround(val * stepsPerMm));
  else if (c == 'b' && val > 0) moveBy(-lround(val * stepsPerMm));
  else if (c == 'c' && val > 0) runCycles(val);
  else if (c == 'h')            { Serial.println("Going home..."); goTo(0); printStatus(); }
  else if (c == 'v' && val > 0) { speedSps = val;  printStatus(); }
  else if (c == 'a' && val > 0) { accelSps2 = val; printStatus(); }
  else if (c == 'n' && val > 0) { cycles = (int)val; printStatus(); }
  else if (c == 'k' && val > 0) { stepsPerMm = val; printStatus(); }
  else if (c == 'z')            { stepper.setCurrentPosition(0); Serial.println("Home set here."); }
  else if (c == 'W' && val > 0) { swingWatchMs = (unsigned long)val; Serial.print("Swing watch time = "); Serial.print(swingWatchMs); Serial.println(" ms"); }
  else if (c == '?')            printStatus();

  // ---- pendulum ----
  else if (c == 'e') { zeroEncoder(); Serial.println("Pole encoder zeroed (should be hanging down)."); }
  else if (c == 'w') pendulumMode(true);
  else if (c == 'B') pendulumMode(false);
  else if (c == 'i') { angleSign = -angleSign; Serial.print("Angle sign now "); Serial.println(angleSign); }
  else if (c == 'L' && val > 0)  { poleLenMm = val; printStatus(); }
  else if (c == 'R' && val > 0)  { railMm = val;    printStatus(); }

  // ---- swing-up gains ----
  else if (c == 'K' && val > 0)  { Ksw  = val; printStatus(); }
  else if (c == 'E' && val >= 0) { Eoff = val; printStatus(); }
  else if (c == 'C' && val >= 0) { Kc   = val; printStatus(); }
  else if (c == 'G' && val >= 0) { Kcv  = val; printStatus(); }
  else if (c == 'S' && val > 0 && val <= 1) { pumpFrac = val; printStatus(); }   // NEW

  // ---- catch window ----
  else if (c == 'A' && val > 0)  { catchDeg  = val; printStatus(); }
  else if (c == 'Q')             { catchEmin = val; printStatus(); }   // can be negative
  else if (c == 'U')             { catchEmax = val; printStatus(); }

  // ---- balance gains ----
  else if (c == 'P' && val > 0)  { Kth  = val; printStatus(); }
  else if (c == 'D' && val >= 0) { Kdth = val; printStatus(); }
  else if (c == 'X' && val >= 0) { Kx   = val; printStatus(); }
  else if (c == 'V' && val >= 0) { Kv   = val; printStatus(); }

  else if (c == '-' || isDigit(c)) moveBy(line.toInt());
  else Serial.println("Unknown command, send ? for status");
}