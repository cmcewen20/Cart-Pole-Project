// Cart-Pole Hardware Test
// Board: Waveshare RP2040-Plus (3.3V logic)
// Moves the cart back and forth a short distance and prints the pole encoder
// angle over Serial so you can confirm the motor, driver and encoder all work.
//
// Serial commands (115200 baud, type a letter and press Enter):
//   g = go (start back-and-forth motion)
//   s = stop motor
//   z = zero the encoder at the current pole position
//
// Library needed: AccelStepper (Library Manager -> "AccelStepper" by Mike McCauley)

#include <AccelStepper.h>

// ---------------- Pin allocations ----------------
const int STEP_PIN   = 9;   // DRV8825 STEP
const int DIR_PIN    = 7;   // DRV8825 DIR
const int POLE_ENC_A = 10;  // 600 P/R encoder channel A
const int POLE_ENC_B = 11;  // 600 P/R encoder channel B

// ---------------- Test settings ----------------
// Assumes full-step mode (200 steps/rev). If your DRV8825 M0-M2 pins are set
// for microstepping, multiply these by the microstep factor (e.g. x16).
const long  TEST_TRAVEL_STEPS = 200;    // distance each way from start (1 motor rev in full step)
const float MAX_SPEED         = 400.0;  // steps/s
const float ACCELERATION      = 800.0;  // steps/s^2

const long  COUNTS_PER_REV = 2400;      // 600 P/R x 4 (quadrature, both edges of A and B)
const unsigned long PRINT_INTERVAL_MS = 100;

// ---------------- Globals ----------------
AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

volatile long encoderCount = 0;
volatile uint8_t lastEncState = 0;

bool motorRunning = false;
unsigned long lastPrint = 0;

// Quadrature lookup: index = (previous AB << 2) | current AB
// +1 / -1 for valid transitions, 0 for no change or an invalid jump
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

void setup() {
  Serial.begin(115200);
  delay(1500);  // give the USB serial port time to open

  // Encoder outputs are open-collector, so they need pull-ups.
  // INPUT_PULLUP pulls them to 3.3V, which is safe for the RP2040.
  pinMode(POLE_ENC_A, INPUT_PULLUP);
  pinMode(POLE_ENC_B, INPUT_PULLUP);
  lastEncState = (digitalRead(POLE_ENC_A) << 1) | digitalRead(POLE_ENC_B);
  attachInterrupt(digitalPinToInterrupt(POLE_ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(POLE_ENC_B), encoderISR, CHANGE);

  stepper.setMinPulseWidth(3);  // DRV8825 needs >= 1.9 us STEP pulses
  stepper.setMaxSpeed(MAX_SPEED);
  stepper.setAcceleration(ACCELERATION);
  stepper.setCurrentPosition(0);

  Serial.println("Cart-pole hardware test ready.");
  Serial.println("Commands: g = go, s = stop, z = zero encoder");
  Serial.println("Spin the pole by hand first to check the encoder reads.");
}

void loop() {
  // ---- Serial commands ----
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'g') {
      motorRunning = true;
      stepper.moveTo(TEST_TRAVEL_STEPS);
      Serial.println(">> Motor running");
    } else if (c == 's') {
      motorRunning = false;
      stepper.stop();  // decelerates to a stop
      Serial.println(">> Motor stopping");
    } else if (c == 'z') {
      zeroEncoder();
      Serial.println(">> Encoder zeroed");
    }
  }

  // ---- Back-and-forth motion ----
  if (motorRunning && stepper.distanceToGo() == 0) {
    // reached one end, head to the other
    stepper.moveTo(stepper.currentPosition() > 0 ? -TEST_TRAVEL_STEPS : TEST_TRAVEL_STEPS);
  }
  stepper.run();  // call as often as possible

  // ---- Status print ----
  if (millis() - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = millis();
    long counts = readEncoder();
    float angleDeg = counts * 360.0 / COUNTS_PER_REV;
    Serial.print("cart_steps: ");
    Serial.print(stepper.currentPosition());
    Serial.print("\tenc_counts: ");
    Serial.print(counts);
    Serial.print("\tpole_deg: ");
    Serial.println(angleDeg, 2);
  }
}
