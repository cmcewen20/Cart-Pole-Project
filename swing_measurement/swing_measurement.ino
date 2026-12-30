// Cart-pole swing measurement tool
// Moves the cart a set distance, then measures how far the pole swings, sampling at 200 Hz.
// Also measures the pole's natural period. Send ? over serial for the command list.

#include <AccelStepper.h>

// ======================= PINS =======================
const int STEP_PIN   = 9;
const int DIR_PIN    = 7;
const int POLE_ENC_A = 10;
const int POLE_ENC_B = 11;

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

// ============ SETTINGS (all changeable over serial, no recompiling) ============
float speedSps   = 6000;     // v  - cruise speed, steps/s        (~0.19 m/s)
float accelSps2  = 150000;   // a  - accel/decel, steps/s^2       (~4.7 m/s^2)
float stepsPerMm = 31.83;    // m  - steps per mm
unsigned long ampWindowMs = 1500;   // W - how long to measure the swing after the cart stops
bool  logDuringMove = true;  // l  - also log samples while the cart is moving
int   angleSign = 1;         // i  - flip if the angle reads backwards

const unsigned long CYCLE_TEST_MS = 5000;     // c test runs back and forth for 5 s
const unsigned long PERIOD_TEST_MS = 10000;   // p test logs a free swing for 10 s

// ======================= SAMPLING =======================
const unsigned long SAMPLE_US = 5000;         // 200 Hz = one sample every 5 ms
const long  COUNTS_PER_REV = 2400;            // 600 P/R encoder x 4 (quadrature)
const float DEG_PER_COUNT  = 360.0 / COUNTS_PER_REV;   // 0.15 deg resolution

// ======================= ENCODER =======================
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

// Pole angle in encoder counts, 0 = hanging straight down, wrapped to +/- half a rev
long poleCounts() {
  long c = readEncoder() % COUNTS_PER_REV;
  if (c >  COUNTS_PER_REV / 2) c -= COUNTS_PER_REV;
  if (c <= -COUNTS_PER_REV / 2) c += COUNTS_PER_REV;
  return angleSign * c;
}

// ======================= STOP HANDLING =======================

// Checks serial without blocking. Only 'k' stops; anything else is ignored during motion.
bool stopRequested() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == 'k') return true;
  }
  return false;
}

// Immediate stop: kills the move on the spot.
void forceStop() {
  stepper.setCurrentPosition(stepper.currentPosition());   // clears target + speed instantly
  while (Serial.available()) Serial.read();
  Serial.println(">> FORCE STOP (k). If the cart was fast it may have skipped steps -");
  Serial.println("   check its position, move it where you want, then 'z' to set home.");
}

// ======================= 200 Hz SAMPLER =======================
// Fixed 5 ms grid (nextSampleUs += SAMPLE_US) so the rate doesn't drift.
// Each logged line:  D,t_us,cart_steps,pole_counts,phase
//   phase: M = cart moving, S = stopped (amplitude window), P = period test

unsigned long logT0, nextSampleUs, lastSampleUs, maxGapUs;
long sampleCount;

void samplerStart() {
  logT0 = micros();
  nextSampleUs = logT0;
  lastSampleUs = logT0;
  maxGapUs = 0;
  sampleCount = 0;
}

// Takes a sample if 5 ms has passed. Returns true when it did, with the angle in *cnt.
bool samplerTick(char phase, long *cnt) {
  unsigned long now = micros();
  if ((long)(now - nextSampleUs) < 0) return false;
  nextSampleUs += SAMPLE_US;

  if (sampleCount > 0 && now - lastSampleUs > maxGapUs) maxGapUs = now - lastSampleUs;
  lastSampleUs = now;
  sampleCount++;

  *cnt = poleCounts();
  if (phase == 'M' && !logDuringMove) return true;

  Serial.print("D,");
  Serial.print(now - logT0);              Serial.print(',');
  Serial.print(stepper.currentPosition()); Serial.print(',');
  Serial.print(*cnt);                      Serial.print(',');
  Serial.println(phase);
  return true;
}

void printSamplingStats() {
  float avgMs = (sampleCount > 1) ? (lastSampleUs - logT0) / 1000.0 / (sampleCount - 1) : 0;
  Serial.print("   Sampling: "); Serial.print(sampleCount); Serial.print(" samples, avg dt ");
  Serial.print(avgMs, 2); Serial.print(" ms ("); Serial.print(avgMs > 0 ? 1000.0 / avgMs : 0, 0);
  Serial.print(" Hz), max gap "); Serial.print(maxGapUs / 1000.0, 2); Serial.println(" ms");
}

// ======================= MOTION =======================

void applyMotionSettings() {
  stepper.setMaxSpeed(speedSps);
  stepper.setAcceleration(accelSps2);
}

// Accelerate -> cruise -> decelerate to target (AccelStepper's normal profile).
// Logs at 200 Hz if logIt. Returns false if 'k' was pressed.
bool runMoveTo(long target, bool logIt) {
  if (target == stepper.currentPosition()) return true;
  digitalWrite(DIR_PIN, target > stepper.currentPosition() ? HIGH : LOW);
  delayMicroseconds(5);
  applyMotionSettings();
  stepper.moveTo(target);

  long cnt;
  unsigned long lastChk = millis();
  while (stepper.distanceToGo() != 0) {
    stepper.run();
    if (logIt) samplerTick('M', &cnt);
    if (millis() - lastChk >= 20) {
      lastChk = millis();
      if (stopRequested()) { forceStop(); return false; }
    }
  }
  return true;
}

// ======================= TASK 1: c - 5 s back-and-forth test =======================
// Shuttles +/- mm around the current spot for 5 s, then returns to the start.
// If it doesn't land exactly back on its start mark, steps were skipped -> lower v or a.
void cycleTest(float mm) {
  long start = stepper.currentPosition();
  long t = lround(mm * stepsPerMm);
  Serial.print(">> Cycle test: +/-"); Serial.print(mm, 1);
  Serial.println(" mm for 5 s  (k to stop)");

  unsigned long t0 = millis();
  int n = 0;
  while (millis() - t0 < CYCLE_TEST_MS) {
    if (!runMoveTo(start + t, false)) return;
    if (!runMoveTo(start - t, false)) return;
    n++;
  }
  if (!runMoveTo(start, false)) return;

  Serial.print(">> Done: "); Serial.print(n); Serial.print(" cycles in ");
  Serial.print((millis() - t0) / 1000.0, 1); Serial.println(" s.");
  Serial.println("   Is the cart exactly back on its start mark? If not, lower v or a.");
}

// ======================= TASK 3: amplitude right after the stop =======================
// Samples at 200 Hz for ampWindowMs after the cart stops.
// Amplitude = (max - min) / 2  -> cancels any zero offset in the encoder.
bool measureAmplitudeAfterStop(float *ampDeg) {
  long cnt, mn = 100000, mx = -100000;
  unsigned long tStop = millis(), lastChk = millis();

  while (millis() - tStop < ampWindowMs) {
    if (samplerTick('S', &cnt)) {
      if (cnt < mn) mn = cnt;
      if (cnt > mx) mx = cnt;
    }
    if (millis() - lastChk >= 20) {
      lastChk = millis();
      if (stopRequested()) { Serial.println(">> Measurement cancelled (k)"); return false; }
    }
  }
  *ampDeg = (mx - mn) * DEG_PER_COUNT / 2.0;
  return true;
}

// ======================= TASK 2: f / b manual moves =======================
// One trial: move D mm, then measure the swing right after the stop.
void manualMove(float mm) {
  long startPos   = stepper.currentPosition();
  float startDeg  = poleCounts() * DEG_PER_COUNT;

  Serial.print(">> Move "); Serial.print(mm, 1); Serial.println(" mm  (k to stop)");
  samplerStart();                                         // one continuous 200 Hz log
  if (!runMoveTo(startPos + lround(mm * stepsPerMm), true)) return;

  float amp;
  if (!measureAmplitudeAfterStop(&amp)) return;

  // machine-readable line for the Python logger
  Serial.print("RESULT,"); Serial.print(fabs(mm), 1); Serial.print(',');
  Serial.print(amp, 2); Serial.print(','); Serial.println(startDeg, 2);

  // human-readable
  Serial.print(">> D = "); Serial.print(fabs(mm), 1); Serial.print(" mm   amplitude = ");
  Serial.print(amp, 2); Serial.println(" deg");
  printSamplingStats();
  if (fabs(startDeg) > 1.0)
    Serial.println("   WARNING: pole wasn't still at the start - let it settle and redo this D.");
}

// ======================= EXTRA: p - natural period =======================
// Swing the pole gently by hand (~10 deg), let go, then send p.
// Logs 10 s at 200 Hz and times the upward zero-crossings.
void measurePeriod() {
  Serial.println(">> Period test: 10 s - pole should be swinging freely (k to cancel)");
  samplerStart();

  const long HYS = 3;                    // counts of hysteresis so noise can't fake a crossing
  long cnt;
  bool armed = false;
  unsigned long firstCross = 0, lastCross = 0;
  int crossings = 0;
  unsigned long t0 = millis(), lastChk = millis();

  while (millis() - t0 < PERIOD_TEST_MS) {
    if (samplerTick('P', &cnt)) {
      if (cnt < -HYS) armed = true;
      if (armed && cnt > 0) {            // upward crossing = one full period since the last
        armed = false;
        if (crossings == 0) firstCross = lastSampleUs;
        lastCross = lastSampleUs;
        crossings++;
      }
    }
    if (millis() - lastChk >= 20) {
      lastChk = millis();
      if (stopRequested()) { Serial.println(">> Period test cancelled (k)"); return; }
    }
  }

  if (crossings < 3) { Serial.println(">> Not enough swings detected - give it a bigger push."); return; }
  float T = (lastCross - firstCross) / 1e6 / (crossings - 1);
  Serial.print("PERIOD,"); Serial.print(T * 1000.0, 1); Serial.print(','); Serial.println(1.0 / T, 3);
  Serial.print(">> Natural period T = "); Serial.print(T, 3); Serial.print(" s (");
  Serial.print(T * 1000.0, 0); Serial.print(" ms)   f = "); Serial.print(1.0 / T, 3);
  Serial.print(" Hz   from "); Serial.print(crossings - 1); Serial.println(" full swings");
  printSamplingStats();
  Serial.print("   Tip: set the amplitude window to ~1.2 periods:  W");
  Serial.println((unsigned long)(T * 1200.0));
}

// ======================= STATUS / SETUP / COMMANDS =======================

void printStatus() {
  Serial.print("v = "); Serial.print(speedSps, 0); Serial.print(" steps/s (");
  Serial.print(speedSps / stepsPerMm / 1000.0, 3); Serial.println(" m/s)");
  Serial.print("a = "); Serial.print(accelSps2, 0); Serial.print(" steps/s^2 (");
  Serial.print(accelSps2 / stepsPerMm / 1000.0, 2); Serial.println(" m/s^2)");
  Serial.print("m = "); Serial.print(stepsPerMm, 2); Serial.println(" steps/mm");
  Serial.print("W = "); Serial.print(ampWindowMs); Serial.print(" ms amplitude window   log during move: ");
  Serial.println(logDuringMove ? "ON" : "OFF");
  Serial.print("Cart: "); Serial.print(stepper.currentPosition() / stepsPerMm, 1);
  Serial.print(" mm from home   Pole: "); Serial.print(poleCounts() * DEG_PER_COUNT, 2);
  Serial.println(" deg from hanging");
}

void printHelp() {
  Serial.println("--- Milestone 1 cart tool ---");
  Serial.println("f<mm> / b<mm>  move forward/back, then measure swing amplitude");
  Serial.println("c<mm>          5 s back-and-forth test (e.g. c60)");
  Serial.println("k              FORCE STOP (works during any move or test)");
  Serial.println("h  go home     z  set home here     e  zero pole (hanging still)");
  Serial.println("p              measure natural period (swing pole first)");
  Serial.println("v<sps> a<sps2> m<steps/mm> W<ms>  settings   l  toggle move logging");
  Serial.println("i  flip angle sign     ?  status");
}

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

  printHelp();
  printStatus();
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  char c = line.charAt(0);
  float val = line.substring(1).toFloat();

  if      (c == 'f' && val > 0) manualMove(val);
  else if (c == 'b' && val > 0) manualMove(-val);
  else if (c == 'c' && val > 0) cycleTest(val);
  else if (c == 'k')            Serial.println(">> Nothing moving.");
  else if (c == 'h')            { Serial.println(">> Going home (k to stop)"); if (runMoveTo(0, false)) printStatus(); }
  else if (c == 'z')            { stepper.setCurrentPosition(0); Serial.println(">> Home set here."); }
  else if (c == 'e')            { zeroEncoder(); Serial.println(">> Pole zeroed (should be hanging still)."); }
  else if (c == 'p')            measurePeriod();
  else if (c == 'v' && val > 0) { speedSps = val;   printStatus(); }
  else if (c == 'a' && val > 0) { accelSps2 = val;  printStatus(); }
  else if (c == 'm' && val > 0) { stepsPerMm = val; printStatus(); }
  else if (c == 'W' && val > 0) { ampWindowMs = (unsigned long)val; printStatus(); }
  else if (c == 'l')            { logDuringMove = !logDuringMove; printStatus(); }
  else if (c == 'i')            { angleSign = -angleSign; Serial.print(">> Angle sign "); Serial.println(angleSign); }
  else if (c == '?')            { printHelp(); printStatus(); }
  else Serial.println("Unknown command - send ? for help");
}
