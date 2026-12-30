// Cart-Pole Inverted Pendulum Balancer
// Board: Waveshare RP2040-Plus (3.3V logic)
//
// Holds the pole upright by moving the cart under it. A PD controller on the
// pole angle (plus a weak cart-position term to stay centred) computes a cart
// acceleration; that is integrated to a speed and sent to the stepper.
//
// THIS DOES NOT SWING THE POLE UP. You hold the pole upright by hand, and the
// controller takes over once it's close to vertical.
//
// ---------------- How to use ----------------
// Serial Monitor at 115200 baud, send one command per line:
//   z        = zero encoder  (do this with the pole hanging STRAIGHT DOWN, still)
//   a        = arm           (put the cart in the middle of the rail first;
//                             controller engages when you lift the pole within
//                             ±ENGAGE_DEG of upright)
//   s        = stop / disarm
//   P<num>   = set angle gain        e.g. P45
//   D<num>   = set angle-rate gain   e.g. D6
//   X<num>   = set cart position gain e.g. X1.5
//   V<num>   = set cart velocity gain e.g. V2
//   ?        = print current gains
//
// ---------------- Before the first run ----------------
// 1. Set MICROSTEPS to match your DRV8825 M0-M2 jumpers.
// 2. Set MM_PER_REV for your pulley (GT2 belt x 20-tooth pulley = 40 mm).
// 3. Check the sign: send z (pole hanging down), then hold the pole up and tilt
//    it toward the side the cart moves for POSITIVE steps (the direction it went
//    first in the test sketch). pole_deg should go POSITIVE. If not, flip
//    ANGLE_SIGN to -1.
// 4. Set RAIL_LIMIT_MM to a bit less than half your usable rail length.
//
// Library: AccelStepper

#include <AccelStepper.h>

// ---------------- Pin allocations ----------------
const int STEP_PIN   = 9;
const int DIR_PIN    = 7;
const int POLE_ENC_A = 10;
const int POLE_ENC_B = 11;

// ---------------- Hardware settings ----------------
const int   MICROSTEPS     = 1;      // 1, 2, 4, 8, 16 or 32 (match M0-M2 jumpers)
const float MM_PER_REV     = 40.0;   // belt travel per motor rev (GT2 x 20T = 40 mm)
const float STEPS_PER_MM   = 200.0 * MICROSTEPS / MM_PER_REV;
const long  COUNTS_PER_REV = 2400;   // 600 P/R x 4
const int   ANGLE_SIGN     = 1;      // flip to -1 if the sign check fails

// ---------------- Safety limits ----------------
const float RAIL_LIMIT_MM  = 150.0;  // stop if cart goes further than this from centre
const float ENGAGE_DEG     = 8.0;    // controller starts when pole is within this of upright
const float FAIL_DEG       = 30.0;   // give up if pole falls past this
const float MAX_ACCEL      = 8.0;    // m/s^2, cart acceleration clamp (measured limit)
const float MAX_SPEED      = 1.4;    // m/s, cart speed clamp (measured limit)

// ---------------- Controller gains (start here, then tune) ----------------
// cart_accel [m/s^2] = Kth*theta + Kdth*theta_dot + Kx*x + Kv*v
// All positive with this sign convention.
float Kth  = 40.0;   // per rad
float Kdth = 5.0;    // per rad/s
float Kx   = 0.0;    // per m    (start at 0, add once it balances)
float Kv   = 0.0;    // per m/s  (start at 0, add once it balances)

const unsigned long CONTROL_PERIOD_US = 5000;   // 200 Hz control loop
const float DT = CONTROL_PERIOD_US / 1e6;
const float RATE_FILTER = 0.5;                   // 0..1, lower = smoother theta_dot

// ---------------- Globals ----------------
AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

volatile long encoderCount = 0;
volatile uint8_t lastEncState = 0;

bool armed = false;
bool balancing = false;
float cartVel = 0;        // m/s, commanded
float prevTheta = 0;
float thetaDot = 0;
unsigned long lastControl = 0;
unsigned long lastPrint = 0;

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

// Pole angle from upright in radians, wrapped to (-pi, pi].
// Assumes the encoder was zeroed with the pole hanging down.
float poleAngleFromUpright() {
  long c = readEncoder() - COUNTS_PER_REV / 2;   // upright = half a turn from down
  c %= COUNTS_PER_REV;
  if (c > COUNTS_PER_REV / 2)   c -= COUNTS_PER_REV;
  if (c <= -COUNTS_PER_REV / 2) c += COUNTS_PER_REV;
  return ANGLE_SIGN * c * 2.0 * PI / COUNTS_PER_REV;
}

float cartPosM() {
  return stepper.currentPosition() / STEPS_PER_MM / 1000.0;
}

void stopMotor(const char *reason) {
  balancing = false;
  armed = false;
  cartVel = 0;
  stepper.setSpeed(0);
  Serial.print(">> STOPPED: ");
  Serial.println(reason);
}

void printGains() {
  Serial.print("Kth="); Serial.print(Kth);
  Serial.print("  Kdth="); Serial.print(Kdth);
  Serial.print("  Kx="); Serial.print(Kx);
  Serial.print("  Kv="); Serial.println(Kv);
}

void handleSerial() {
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case 'z': {
      noInterrupts(); encoderCount = 0; interrupts();
      Serial.println(">> Encoder zeroed (pole should be hanging down)");
      break;
    }
    case 'a':
      stepper.setCurrentPosition(0);   // current cart spot = centre
      cartVel = 0;
      armed = true;
      balancing = false;
      Serial.println(">> Armed. Lift the pole to upright.");
      break;
    case 's': stopMotor("user"); break;
    case 'P': Kth  = Serial.parseFloat(); printGains(); break;
    case 'D': Kdth = Serial.parseFloat(); printGains(); break;
    case 'X': Kx   = Serial.parseFloat(); printGains(); break;
    case 'V': Kv   = Serial.parseFloat(); printGains(); break;
    case '?': printGains(); break;
    default: break;   // ignore newlines etc.
  }
}

void controlStep() {
  float theta = poleAngleFromUpright();
  float rawRate = (theta - prevTheta) / DT;
  thetaDot = RATE_FILTER * rawRate + (1.0 - RATE_FILTER) * thetaDot;
  prevTheta = theta;

  float x = cartPosM();

  // Engage when armed and the pole is near vertical
  if (armed && !balancing && fabs(theta) < radians(ENGAGE_DEG)) {
    balancing = true;
    cartVel = 0;
    thetaDot = 0;
    Serial.println(">> Balancing");
  }

  if (!balancing) return;

  // Safety cut-outs
  if (fabs(theta) > radians(FAIL_DEG))      { stopMotor("pole fell"); return; }
  if (fabs(x) > RAIL_LIMIT_MM / 1000.0)     { stopMotor("rail limit"); return; }

  // Control law -> cart acceleration
  float accel = Kth * theta + Kdth * thetaDot + Kx * x + Kv * cartVel;
  accel = constrain(accel, -MAX_ACCEL, MAX_ACCEL);

  // Integrate to speed and send to the stepper
  cartVel += accel * DT;
  cartVel = constrain(cartVel, -MAX_SPEED, MAX_SPEED);
  stepper.setSpeed(cartVel * 1000.0 * STEPS_PER_MM);   // steps/s
}

void setup() {
  Serial.begin(115200);
  delay(1500);

  pinMode(POLE_ENC_A, INPUT_PULLUP);
  pinMode(POLE_ENC_B, INPUT_PULLUP);
  lastEncState = (digitalRead(POLE_ENC_A) << 1) | digitalRead(POLE_ENC_B);
  attachInterrupt(digitalPinToInterrupt(POLE_ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(POLE_ENC_B), encoderISR, CHANGE);

  stepper.setMinPulseWidth(3);
  stepper.setMaxSpeed(MAX_SPEED * 1000.0 * STEPS_PER_MM * 1.1);
  stepper.setSpeed(0);

  Serial.println("Cart-pole balancer ready.");
  Serial.println("1) Hang pole down, send z   2) Centre cart, send a   3) Lift pole up");
  printGains();
}

void loop() {
  handleSerial();

  unsigned long now = micros();
  if (now - lastControl >= CONTROL_PERIOD_US) {
    lastControl += CONTROL_PERIOD_US;
    controlStep();
  }

  stepper.runSpeed();   // must run as often as possible

  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    Serial.print(balancing ? "BAL " : (armed ? "ARM " : "OFF "));
    Serial.print("pole_deg: ");  Serial.print(degrees(prevTheta), 1);
    Serial.print("\tcart_mm: "); Serial.print(cartPosM() * 1000.0, 1);
    Serial.print("\tvel: ");     Serial.println(cartVel, 2);
  }
}
