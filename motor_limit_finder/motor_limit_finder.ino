// Cart-Pole Motor Limit Finder
// Board: Waveshare RP2040-Plus
//
// Finds the fastest speed and acceleration the cart can do WITHOUT the stepper
// skipping steps. It steps up through test levels; after each one you check
// whether the cart came back to its start mark and type y (pass) or n (fail).
// Results are in m/s and m/s^2, the same units as MAX_SPEED / MAX_ACCEL in the
// balancer sketch.
//
// ---------------- How to use ----------------
// 1. Set MICROSTEPS, MM_PER_REV and RAIL_LIMIT_MM below to match the balancer.
// 2. Put a piece of tape on the rail at the cart's centre position.
// 3. Leave the pole attached (hanging down) so the moving mass is realistic.
// 4. Serial Monitor at 115200 baud:
//      1 = run max SPEED test
//      2 = run max ACCEL test (uses the speed found in test 1)
//      s = abort during a move
//    After each level, look at the cart:
//      y = it's back on the tape and moved smoothly (pass)
//      n = it stalled, buzzed, or ended up off the tape (fail)
//      r = repeat this level
//    Slide the cart back onto the tape after any fail before testing again.
//
// Library: AccelStepper

#include <AccelStepper.h>

const int STEP_PIN = 9;
const int DIR_PIN  = 7;

// ---------------- Match these to the balancer ----------------
const int   MICROSTEPS    = 1;
const float MM_PER_REV    = 40.0;
const float RAIL_LIMIT_MM = 150.0;   // max distance from centre each way
const float STEPS_PER_MM  = 200.0 * MICROSTEPS / MM_PER_REV;

// ---------------- Test settings ----------------
const float SPEED_LEVELS[] = {0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 1.0, 1.2, 1.5, 2.0};   // m/s
const float ACCEL_LEVELS[] = {2, 4, 6, 8, 10, 13, 16, 20, 25, 30, 40, 50};             // m/s^2
const int   NUM_SPEED = sizeof(SPEED_LEVELS) / sizeof(SPEED_LEVELS[0]);
const int   NUM_ACCEL = sizeof(ACCEL_LEVELS) / sizeof(ACCEL_LEVELS[0]);

const int   CYCLES        = 3;      // back-and-forth trips per level
const float SAFETY_FACTOR = 0.75;   // recommend this fraction of the last passing value
const float ACCEL_TEST_TRAVEL_MM = 40.0;   // short moves so acceleration dominates
const float STEP_RATE_WARN = 15000; // steps/s; AccelStepper gets unreliable above ~this

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

float foundSpeed = 0.5;   // default used by test 2 if test 1 hasn't been run
bool  speedTested = false;

long mmToSteps(float mm) { return lround(mm * STEPS_PER_MM); }
float mpsToSteps(float v) { return v * 1000.0 * STEPS_PER_MM; }

// Runs the motor to a target. Returns false if the user aborted with 's'.
bool runTo(long target) {
  stepper.moveTo(target);
  while (stepper.distanceToGo() != 0) {
    stepper.run();
    if (Serial.available() && Serial.peek() == 's') {
      Serial.read();
      stepper.stop();
      while (stepper.distanceToGo() != 0) stepper.run();  // decelerate
      Serial.println(">> Aborted");
      return false;
    }
  }
  return true;
}

// Back-and-forth between -travel and +travel, then return to centre.
bool runCycles(float speed, float accel, float travelMm) {
  stepper.setCurrentPosition(0);
  stepper.setMaxSpeed(mpsToSteps(speed));
  stepper.setAcceleration(mpsToSteps(accel));
  long t = mmToSteps(travelMm);
  for (int i = 0; i < CYCLES; i++) {
    if (!runTo(t))  return false;
    if (!runTo(-t)) return false;
  }
  return runTo(0);
}

// Waits for y / n / r. Ignores newlines and other characters.
char askResult() {
  Serial.println("   Back on the tape and smooth? (y = pass, n = fail, r = repeat)");
  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c == 'y' || c == 'n' || c == 'r') return c;
    }
  }
}

void printLevel(const char *label, float speed, float accel, float travel) {
  Serial.print(label);
  Serial.print("  speed="); Serial.print(speed, 2);
  Serial.print(" m/s  accel="); Serial.print(accel, 1);
  Serial.print(" m/s^2  travel=+/-"); Serial.print(travel, 0);
  Serial.print(" mm  peak step rate="); Serial.print(mpsToSteps(speed), 0);
  Serial.println(" steps/s");
  if (mpsToSteps(speed) > STEP_RATE_WARN) {
    Serial.println("   WARNING: step rate is high for AccelStepper; a fail here may be the");
    Serial.println("   code, not the motor. Try fewer microsteps if you need more speed.");
  }
}

void speedTest() {
  Serial.println("\n=== MAX SPEED TEST ===");
  float travel = RAIL_LIMIT_MM * 0.9;
  float lastPass = 0;

  for (int i = 0; i < NUM_SPEED; i++) {
    float v = SPEED_LEVELS[i];
    // pick an acceleration gentle enough to test speed, but high enough to
    // actually reach v within the travel available
    float a = max(3.0f, 1.5f * v * v / (travel / 1000.0f));
    printLevel("Level", v, a, travel);

    if (!runCycles(v, a, travel)) return;
    char r = askResult();
    if (r == 'r') { i--; continue; }
    if (r == 'n') break;
    lastPass = v;
  }

  if (lastPass == 0) {
    Serial.println("Failed at the first level - check driver current and wiring.");
    return;
  }
  foundSpeed = lastPass * SAFETY_FACTOR;
  speedTested = true;
  Serial.print("\nLast passing speed: "); Serial.print(lastPass, 2); Serial.println(" m/s");
  Serial.print("Recommended MAX_SPEED = "); Serial.print(foundSpeed, 2); Serial.println(";");
  Serial.println("Now send 2 to find max acceleration.");
}

void accelTest() {
  Serial.println("\n=== MAX ACCEL TEST ===");
  if (!speedTested) {
    Serial.print("(Speed test not run - using default speed ");
    Serial.print(foundSpeed, 2); Serial.println(" m/s)");
  }
  float lastPass = 0;

  for (int i = 0; i < NUM_ACCEL; i++) {
    float a = ACCEL_LEVELS[i];
    printLevel("Level", foundSpeed, a, ACCEL_TEST_TRAVEL_MM);

    if (!runCycles(foundSpeed, a, ACCEL_TEST_TRAVEL_MM)) return;
    char r = askResult();
    if (r == 'r') { i--; continue; }
    if (r == 'n') break;
    lastPass = a;
  }

  if (lastPass == 0) {
    Serial.println("Failed at the first level - check driver current and wiring.");
    return;
  }
  Serial.print("\nLast passing accel: "); Serial.print(lastPass, 1); Serial.println(" m/s^2");
  Serial.print("Recommended MAX_ACCEL = "); Serial.print(lastPass * SAFETY_FACTOR, 1); Serial.println(";");
  Serial.print("Recommended MAX_SPEED = "); Serial.print(foundSpeed, 2); Serial.println(";");
  Serial.println("Paste these into cartpole_balance.ino.");
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  stepper.setMinPulseWidth(3);
  Serial.println("Cart-pole limit finder ready.");
  Serial.println("Centre the cart on your tape mark, then send 1 (speed) or 2 (accel).");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == '1') speedTest();
    else if (c == '2') accelTest();
  }
}
