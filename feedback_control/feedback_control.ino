// Cart-pole test sweeps, damping study and feedback control
// Logs every run as CSV. Gains and settings can be changed over serial without re-uploading.

#include <AccelStepper.h>

const int  STEP_PIN = 9, DIR_PIN = 7, ENC_A = 10, ENC_B = 11;
const long CPR = 2400;                    // counts per revolution = 0.15 deg/count
const unsigned long SAMPLE_US = 5000;     // Sample rate 200 hz
int   angleSign  = -1;                    // flip with 'i'
float speedSps   = 6000;                  // steps/s   (~0.19 m/s)
float accelSps2  = 150000;                // steps/s^2 (~4.7 m/s^2)
float stepsPerMm = 31.83;
int   cycles     = 3;                      // # cycles during c test
unsigned long watchMs = 1500;             // how long to watch the swing AFTER the cart stops
const char CSV_HEADER[] = "run,D_mm,t_us,x_mm,angle_deg,moving\n# SUM,run,D_mm,A_max_deg,A_halfpp_deg,maxGap_ms";

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

// Encoder Setup

volatile long encCount = 0;
volatile uint8_t encLast = 0;
const int8_t QUAD[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

void encoderISR() {
  uint8_t s = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);       // every time A or b changes, it compares to past values and determines if moved, then updates the count
  encCount += QUAD[(encLast << 2) | s];
  encLast = s;
}
long  readEnc()  { noInterrupts(); long c = encCount; interrupts(); return c; } //reads tally
float countsToDeg(long c) {               // 0 = hanging straight down
  c %= CPR;
  if (c > CPR / 2) c -= CPR; else if (c <= -CPR / 2) c += CPR;
  return angleSign * c * 360.0 / CPR;         // removes full spins, so only position angle, keeps within +- 180, converts to degrees
}
float angleDeg() { return countsToDeg(readEnc()); }

//Setup Code for motion

void  flushSerial() { while (Serial.available()) Serial.read(); }  //empty the incoming buffer
float posMm()       { return stepper.currentPosition() / stepsPerMm; }  //where is the position of cart, mm

// Move to absolute step target with the configured profile. Any key = abort.
bool goTo(long target) {
  digitalWrite(DIR_PIN, target > stepper.currentPosition() ? HIGH : LOW); // high if ahead
  delayMicroseconds(5);
  stepper.setMaxSpeed(speedSps);
  stepper.setAcceleration(accelSps2);   //loads motion porifles
  stepper.moveTo(target);   //input target
  for (unsigned long chk = millis(); stepper.distanceToGo() != 0; ) {
    stepper.run();
    if (millis() - chk >= 20) {           //abort check
      chk = millis();
      if (Serial.available()) {
        stepper.setCurrentPosition(stepper.currentPosition());   // instant stop
        flushSerial(); Serial.println(">> STOPPED"); return false;
      }
    }
  }
  return true;        //arrived
}

//
// ALL MOVE CONTROLS m,b,h,z,s -------------------------------------------------------------------------------
// Jog, then report swing amplitude measured ONLY after the cart stops.
void jog(float mm) {
  Serial.print("Moving "); Serial.print(mm, 1); Serial.println(" mm...");   //print what happening
  if (!goTo(stepper.currentPosition() + lround(mm * stepsPerMm))) return;     // calls goto with desired position
  float hi = 0, lo = 0;
  //measure angle
  for (unsigned long t0 = millis(); millis() - t0 < watchMs && !Serial.available(); ) {     //watches the swing after stop, starts a loop, basically once true measure
    float a = angleDeg(); hi = max(hi, a); lo = min(lo, a);  //measures angle, biggest swing + and -
  }
  flushSerial();
  Serial.print("At "); Serial.print(posMm(), 1); Serial.print(" mm | swing after stop: ");    //prints details, distance and height
  Serial.print(max(hi, -lo), 1); Serial.println(" deg");
}
void goHome()  { Serial.println("Going home..."); if (goTo(0)) Serial.println("Home."); }   //go to home
void setHome() { stepper.setCurrentPosition(0); Serial.println("Home set here."); }         // set home

//cycle test
void cycleTest(float mm) {
  long start = stepper.currentPosition(), t = lround(mm * stepsPerMm); //where does cart start
  Serial.print("Cycling +/-"); Serial.print(mm, 1); Serial.print(" mm x "); Serial.println(cycles);   //print whats happening
  if (speedSps * speedSps / accelSps2 > 2.0 * t) {   //will it reach full speed
    Serial.print("Note: too short for full speed, peak ~");   //if not print
    Serial.print(sqrt(2.0 * accelSps2 * t), 0); Serial.println(" steps/s");  //and print speed
  }
  for (int i = 0; i < cycles; i++) if (!goTo(start + t) || !goTo(start - t)) return; //counting loop, and it will move to the desired position
  if (goTo(start)) Serial.println("Done - did it stop exactly where it started?");
}

// =====================================================================
//              OFFICIAL TRIAL (Milestone 1)   T<mm> single | M sweep
// =====================================================================

// ---------- Log buffers: 1200 x 5 ms = 6 s per run (shares the M2 buffers) ----------
const int LOG_MAX = 1200;                 // M1 reuses the M2 buffers (never run at the same time)
extern uint32_t m2T[]; extern int32_t m2X[], m2Enc[];
#define logT   m2T
#define logX   m2X
#define logEnc m2Enc

// ---------- Record: move D mm, sample at 200 Hz until watchMs after stop ----------
// Returns sample count. stopIdx = first sample after the cart stopped (-1 = never).
int record(float D_mm, int &stopIdx) {
  digitalWrite(DIR_PIN, D_mm > 0 ? HIGH : LOW);
  delayMicroseconds(5);
  stepper.setMaxSpeed(speedSps);
  stepper.setAcceleration(accelSps2);
  stepper.move(lround(D_mm * stepsPerMm));
  int n = 0; stopIdx = -1;
  unsigned long t0 = micros(), next = t0, tStop = 0;
  while (n < LOG_MAX) {
    if (stopIdx < 0) {
      stepper.run();
      if (stepper.distanceToGo() == 0) { stopIdx = n; tStop = micros(); }
    } else if (micros() - tStop >= watchMs * 1000UL) break;
    if ((long)(micros() - next) >= 0) {               // fixed 5 ms grid
      next += SAMPLE_US;
      logT[n] = micros() - t0; logX[n] = stepper.currentPosition(); logEnc[n++] = readEnc();
    }
  }
  return n;
}

// ---------- Report: CSV rows, then SUM line (amplitude from AFTER-stop samples only) ----------
float report(int run, float D_mm, int n, int stopIdx) {
  float hi = 0, lo = 0; unsigned long gap = 0;
  for (int i = 0; i < n; i++) {
    float a = countsToDeg(logEnc[i]);
    bool after = stopIdx >= 0 && i >= stopIdx;
    if (after) { hi = max(hi, a); lo = min(lo, a); }
    if (i) gap = max(gap, (unsigned long)(logT[i] - logT[i - 1]));
    Serial.print(run);   Serial.print(','); Serial.print(D_mm, 1);                 Serial.print(',');
    Serial.print(logT[i]); Serial.print(','); Serial.print(logX[i] / stepsPerMm, 2); Serial.print(',');
    Serial.print(a, 2);  Serial.print(','); Serial.println(after ? 0 : 1);
  }
  float A = max(hi, -lo);
  Serial.print("SUM,"); Serial.print(run); Serial.print(','); Serial.print(D_mm, 1); Serial.print(',');
  Serial.print(A, 2); Serial.print(','); Serial.print((hi - lo) / 2.0, 2); Serial.print(',');
  Serial.println(gap / 1000.0, 2);
  if (stopIdx < 0) Serial.println("# WARNING: buffer filled before cart stopped");
  return A;
}

float trial(float D_mm, int run) { int s; int n = record(D_mm, s); return report(run, D_mm, n, s); }

// ---------- Between runs: gentle return home + wait for pendulum to settle ----------
bool slowHome() {
  float v = speedSps, a = accelSps2;
  speedSps = 1500; accelSps2 = 3000;      // slow so we don't set it swinging
  bool ok = goTo(0);
  speedSps = v; accelSps2 = a;
  return ok;
}
bool waitSettle(float tolDeg, unsigned long holdMs, unsigned long timeoutMs) {
  for (unsigned long start = millis(), calm = millis(); millis() - start < timeoutMs; ) {
    if (fabs(angleDeg()) > tolDeg) calm = millis();
    if (millis() - calm >= holdMs) return true;
    if (Serial.available()) { flushSerial(); return false; }
  }
  return false;
}

// ---------- Sweep: home -> settle -> trial, for every D ----------
void sweep(float d0, float d1, float dd) {
  Serial.println(CSV_HEADER);
  int run = 0;
  for (float D = d0; D <= d1 + 0.01; D += dd) {
    if (!slowHome() || !waitSettle(0.5, 1000, 60000)) { Serial.println("# stopped / settle timeout"); return; }
    trial(D, run++);
  }
  slowHome(); Serial.println("# SWEEP DONE");
}

// MileStone2 ======================================================
// MileStone2 ==============================================================

// ---------- M2 settings ----------
const unsigned long M2_SAMPLE_US = 10000;   // 100 Hz (M2 spec) - also the control-loop rate
const float M2_DT = M2_SAMPLE_US / 1e6;
float trackMm = 400;                        // usable travel from home - MEASURE YOURS, set with 't'
const float RAIL_MARGIN = 10;               // closed loop stops this close to either end (mm)
float Kp = 0, Kd = 0;                       // cart accel = Kp*theta + Kd*thetaDot [m/s^2 per rad, per rad/s]
float kickMm = 55;                          // open-loop kick: tune so move ~0.33 s and A >= 15 deg
const unsigned long HOLD_MS = 700, CTRL_MS = 10000;
const float RATE_FILTER = 0.5;              // low-pass on thetaDot (1 = no filtering)
const char M2_HEADER[] = "run,D_mm,t_us,x_mm,angle_deg,phase\n"
  "# phase: 0=open-loop move 1=free swing 2=closed loop\n"
  "# SUM,run,D_mm,A_max_deg,A_halfpp_deg,maxGap_ms,moveTime_ms";

// =====================================================================
//                     M2 DATA LOGGING (100 Hz)
// =====================================================================

// ---------- Log buffers: 2000 x 10 ms = 20 s per run (~26 KB RAM, fits M0) ----------
const int M2_MAX = 2000;
uint32_t m2T[M2_MAX];
int32_t  m2X[M2_MAX], m2Enc[M2_MAX];
uint8_t  m2Ph[M2_MAX];
int m2N = 0;
unsigned long m2T0, m2Next;

void m2Start() { m2N = 0; m2T0 = m2Next = micros(); }

// ---------- Tick: call constantly; every 10 ms stores a sample and returns true (= control tick) ----------
bool m2Tick(uint8_t phase) {
  if ((long)(micros() - m2Next) < 0) return false;
  m2Next += M2_SAMPLE_US;
  if (m2N < M2_MAX) {
    m2T[m2N] = micros() - m2T0; m2X[m2N] = stepper.currentPosition();
    m2Enc[m2N] = readEnc(); m2Ph[m2N++] = phase;
  }
  return true;
}

// ---------- Abort check: every 20 ms, any key = instant stop ----------
bool m2Aborted() {
  static unsigned long chk = 0;
  if (millis() - chk < 20) return false;
  chk = millis();
  if (!Serial.available()) return false;
  stepper.setCurrentPosition(stepper.currentPosition());   // instant stop
  flushSerial(); Serial.println(">> STOPPED"); return true;
}

// ---------- Report: CSV rows, then SUM line (A from free-swing phase 1 only) ----------
void m2Dump(int run, float D_mm) {
  float hi = 0, lo = 0; unsigned long gap = 0, tMove = 0;
  for (int i = 0; i < m2N; i++) {
    float a = countsToDeg(m2Enc[i]);
    if (m2Ph[i] == 0) tMove = m2T[i];
    if (m2Ph[i] == 1) { hi = max(hi, a); lo = min(lo, a); }
    if (i) gap = max(gap, (unsigned long)(m2T[i] - m2T[i - 1]));
    Serial.print(run);    Serial.print(','); Serial.print(D_mm, 1);                Serial.print(',');
    Serial.print(m2T[i]); Serial.print(','); Serial.print(m2X[i] / stepsPerMm, 2); Serial.print(',');
    Serial.print(a, 2);   Serial.print(','); Serial.println(m2Ph[i]);
  }
  Serial.print("SUM,"); Serial.print(run); Serial.print(','); Serial.print(D_mm, 1); Serial.print(',');
  Serial.print(max(hi, -lo), 2); Serial.print(','); Serial.print((hi - lo) / 2.0, 2); Serial.print(',');
  Serial.print(gap / 1000.0, 2); Serial.print(','); Serial.println(tMove / 1000.0, 0);
  if (m2N >= M2_MAX) Serial.println("# WARNING: log buffer full - data truncated");
}

// ---------- Building blocks: logged move (phase 0) and logged hold (phase 1) ----------
bool m2Move(float D_mm) {
  digitalWrite(DIR_PIN, D_mm > 0 ? HIGH : LOW); delayMicroseconds(5);
  stepper.setMaxSpeed(speedSps); stepper.setAcceleration(accelSps2);
  stepper.move(lround(D_mm * stepsPerMm));
  while (stepper.distanceToGo() != 0) { stepper.run(); m2Tick(0); if (m2Aborted()) return false; }
  return true;
}
bool m2Hold(unsigned long ms) {             // cart still, pendulum swings freely
  for (unsigned long t0 = millis(); millis() - t0 < ms; ) { m2Tick(1); if (m2Aborted()) return false; }
  return true;
}

// =====================================================================
//       M2 OPEN LOOP   S sweep 50-350 mm @ 10 mm | F<s> free decay
// =====================================================================

// ---------- Single trial: move D, record free swing after stop ----------
void m2Trial(float D_mm, int run) {
  m2Start();
  if (m2Move(D_mm)) m2Hold(watchMs);
  m2Dump(run, D_mm);
}

// ---------- Sweep: home -> settle -> trial, 31 distances (reuses M1 slowHome/waitSettle) ----------
void m2Sweep(float d0, float d1, float dd) {
  Serial.println(M2_HEADER);
  int run = 0;
  for (float D = d0; D <= d1 + 0.01; D += dd) {
    if (!slowHome() || !waitSettle(0.5, 1000, 60000)) { Serial.println("# stopped / settle timeout"); return; }
    m2Trial(D, run++);
  }
  slowHome(); Serial.println("# SWEEP DONE");
}

// ---------- System ID: kick, then record a long free decay ----------
// Peak spacing -> natural frequency; peak ratio (log decrement) -> damping
void freeDecay(float seconds) {
  Serial.println(M2_HEADER);
  m2Start();
  if (m2Move(kickMm)) m2Hold(seconds * 1000);
  m2Dump(0, kickMm);
}

// =====================================================================
//      M2 CLOSED LOOP   R run task | p<Kp> d<Kd> gains | D<mm> kick
// =====================================================================

// ---------- Cart speed command (sets DIR on direction change) ----------
int lastDir = 0;
void setCartSpeed(float vMps) {
  float sps = vMps * 1000.0 * stepsPerMm;
  int dir = (sps > 0) - (sps < 0);
  if (dir && dir != lastDir) { digitalWrite(DIR_PIN, dir > 0 ? HIGH : LOW); delayMicroseconds(5); lastDir = dir; }
  stepper.setSpeed(sps);
}

// ---------- Feedback loop: cart accel = Kp*theta + Kd*thetaDot (phase 2) ----------
bool closedLoop(unsigned long ms) {
  float aMax = accelSps2 / stepsPerMm / 1000.0, vMax = speedSps / stepsPerMm / 1000.0;   // m/s^2, m/s
  float vel = 0, thDot = 0, thPrev = radians(angleDeg());
  lastDir = 0;
  stepper.setMaxSpeed(speedSps * 1.1);
  for (unsigned long t0 = millis(); millis() - t0 < ms; ) {
    stepper.runSpeed();
    if (m2Tick(2)) {                                           // 100 Hz control update
      float th = radians(angleDeg());
      thDot = RATE_FILTER * (th - thPrev) / M2_DT + (1 - RATE_FILTER) * thDot;   // filtered angular velocity
      thPrev = th;
      float acc = constrain(Kp * th + Kd * thDot, -aMax, aMax);                 // feedback law
      vel = constrain(vel + acc * M2_DT, -vMax, vMax);                          // accel -> speed
      setCartSpeed(vel);
      float x = posMm();
      if (x < RAIL_MARGIN || x > trackMm - RAIL_MARGIN) {
        stepper.setCurrentPosition(stepper.currentPosition()); Serial.println(">> RAIL LIMIT"); return false;
      }
    }
    if (m2Aborted()) return false;
  }
  stepper.setCurrentPosition(stepper.currentPosition());       // stop
  return true;
}

// ---------- Standard task: kick -> 0.7 s hold -> 10 s closed loop, all logged ----------
// Run once with p0 d0 for the no-feedback control case
void runTask() {
  Serial.println(M2_HEADER);
  Serial.print("# TASK Kp="); Serial.print(Kp, 3); Serial.print(" Kd="); Serial.print(Kd, 3);
  Serial.print(" kick="); Serial.print(kickMm, 1); Serial.println(" mm");
  if (fabs(angleDeg()) > 1.0) Serial.println("# note: pole wasn't still at start");
  m2Start();
  bool ok = m2Move(kickMm) && m2Hold(HOLD_MS) && closedLoop(CTRL_MS);
  m2Dump(0, kickMm);
  if (!ok) Serial.println("# run ended early");
}

// MileStone3 ==============================================================
// 21 runs per bolt config, D = 50..70 mm (1 mm steps), 100 Hz, 5 s free swing after the cart stops.
// Uses the SAME v/a for every run - do NOT change v or a between bolt configurations.
int m3Bolts = 3;                              // set with B1 / B2 / B3 (labels the output)
const unsigned long M3_FREE_MS = 5000;        // 5 s free swing after cart stops

void m3Dump(float D_mm) {
  float hi = 0, lo = 0; unsigned long gap = 0, tMove = 0;
  for (int i = 0; i < m2N; i++) {
    float a = countsToDeg(m2Enc[i]);
    if (m2Ph[i] == 0) tMove = m2T[i];
    if (m2Ph[i] == 1) { hi = max(hi, a); lo = min(lo, a); }
    if (i) gap = max(gap, (unsigned long)(m2T[i] - m2T[i - 1]));
    Serial.print(m3Bolts); Serial.print(','); Serial.print(D_mm, 1);                Serial.print(',');
    Serial.print(m2T[i]);  Serial.print(','); Serial.print(m2X[i] / stepsPerMm, 2); Serial.print(',');
    Serial.print(a, 2);    Serial.print(','); Serial.println(m2Ph[i]);
  }
  if (m2N >= M2_MAX) Serial.println("# WARNING: log buffer full - data truncated");
  Serial.print("END,"); Serial.print(m3Bolts); Serial.print(','); Serial.print(D_mm, 1); Serial.print(',');
  Serial.print(max(hi, -lo), 2); Serial.print(','); Serial.print(gap / 1000.0, 2); Serial.print(',');
  Serial.print(tMove / 1000.0, 0); Serial.print(','); Serial.println(m2N);
}

bool m3Trial(float D_mm) {
  if (!slowHome() || !waitSettle(0.5, 1000, 60000)) { Serial.println("# FAIL stopped / settle timeout"); return false; }
  Serial.println("bolts,D_mm,t_us,x_mm,angle_deg,phase");
  m2Start();
  bool ok = m2Move(D_mm) && m2Hold(M3_FREE_MS);
  m3Dump(D_mm);
  if (!ok) Serial.println("# FAIL run aborted");
  return ok;
}

void m3Sweep() {
  for (int D = 50; D <= 70; D++) if (!m3Trial(D)) return;
  slowHome(); Serial.println("# M3 SWEEP DONE");
}

// =====================================================================
//                          SETUP + COMMANDS
// =====================================================================
void printStatus() {
  Serial.print("v="); Serial.print(speedSps, 0);   Serial.print(" a=");    Serial.print(accelSps2, 0);
  Serial.print(" k="); Serial.print(stepsPerMm, 2); Serial.print(" n=");    Serial.print(cycles);
  Serial.print(" W="); Serial.print(watchMs);       Serial.print(" sign="); Serial.print(angleSign);
  Serial.print(" track="); Serial.print(trackMm, 0);
  Serial.print(" | Kp="); Serial.print(Kp, 3); Serial.print(" Kd="); Serial.print(Kd, 3);
  Serial.print(" kick="); Serial.print(kickMm, 1);
  Serial.print(" | pos "); Serial.print(posMm(), 1); Serial.print(" mm | pole ");
  Serial.print(angleDeg(), 1); Serial.println(" deg");
}

void setup() {
  Serial.begin(115200); Serial.setTimeout(50); delay(1500);
  pinMode(ENC_A, INPUT_PULLUP); pinMode(ENC_B, INPUT_PULLUP); pinMode(DIR_PIN, OUTPUT);
  encLast = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encoderISR, CHANGE);
  stepper.setMinPulseWidth(3);
  Serial.println("Move: f b h z | Test: c | M1: T M | M2: S F R p d D t | M3: B X Y | Set: v a n k W | e i ?");
  printStatus();
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n'); line.trim();
  if (!line.length()) return;
  char c = line.charAt(0); float val = line.substring(1).toFloat();
  switch (c) {
    // ---- move controls ----
    case 'f': if (val > 0) jog(val);  break;
    case 'b': if (val > 0) jog(-val); break;
    case 'h': goHome();  break;
    case 'z': setHome(); break;
    // ---- cycle test ----
    case 'c': if (val > 0) cycleTest(val); break;
    // ---- M1 (200 Hz) ----
    case 'T': if (val > 0) { Serial.println(CSV_HEADER); trial(val, 0); } break;
    case 'M': sweep(50, 300, 25); break;
    // ---- M2 open loop (100 Hz) ----
    case 'S': m2Sweep(50, 350, 10); break;
    case 'F': freeDecay(val > 0 ? val : 19); break;
    // ---- M2 closed loop ----
    case 'R': runTask(); break;
    case 'p': Kp = val; printStatus(); break;                      // gains can be negative
    case 'd': Kd = val; printStatus(); break;
    case 'D': if (val > 0) kickMm  = val; printStatus(); break;
    case 't': if (val > 0) trackMm = val; printStatus(); break;
    // ---- M3 ----
    case 'B': if (val >= 1 && val <= 3) { m3Bolts = (int)val; Serial.print("Bolts = "); Serial.println(m3Bolts); } break;
    case 'X': if (val > 0) m3Trial(val); break;     // one run, e.g. X60
    case 'Y': m3Sweep(); break;                     // all 21 runs, 50..70 mm
    // ---- settings ----
    case 'v': if (val > 0) speedSps   = val; printStatus(); break;
    case 'a': if (val > 0) accelSps2  = val; printStatus(); break;
    case 'n': if (val > 0) cycles     = val; printStatus(); break;
    case 'k': if (val > 0) stepsPerMm = val; printStatus(); break;
    case 'W': if (val > 0) watchMs    = val; printStatus(); break;
    // ---- sensor ----
    case 'e': noInterrupts(); encCount = 0; interrupts(); Serial.println("Pole zeroed (hanging)."); break;
    case 'i': angleSign = -angleSign; printStatus(); break;
    case '?': printStatus(); break;
    default:  Serial.println("Unknown - send ?");
  }
}
