# Cart-Pole

![The pole swinging up from hanging and spinning over the top](images/spin.gif)

*The Spin Challenge: get as many spins as possible in 4 seconds, just by moving the cart.*

Arduino code for a cart-pole: a motorized cart on a rail with a free-swinging pole attached. The goal was to understand how the pole swings, then control that swing by moving the cart.

This was a term project for MECH 302 at Queen's University, done in a team of four. It had three stages, then a set of challenges:

1. **Move and measure:** move the cart set distances and record how far the pole swings.
2. **Model and control:** work out the pole's natural frequency and damping, then use feedback to stop the swing, keep it going, or speed it up.
3. **Damping study:** change the pole's weight and test how that affects the way the swing dies out.
4. **Challenges:** the Spin Challenge and the Crane Challenge, both shown below.

## Spin Challenge

**Goal:** get as many spins as possible in 4 seconds. Each time the pole goes over the top counts as one.

The pole starts hanging still, and nothing pushes it directly. Only the cart moves. It rocks back and forth in time with the pole, so each swing goes higher until the pole goes right over the top and keeps spinning.

**Result:** 2 spins in 4 seconds, with the first at about 3.3 seconds.

![Pole angle and cart position during the spin run. Each dashed red line is one pass over the top](images/spin_graph.png)

## Crane Challenge

**Goal:** move the cart to a target quickly and stop without leaving the pole swinging, like a crane carrying a load.

**Result:** on this 146 mm move, the cart stopped in 1.35 seconds with less than half a degree of swing left.

![The cart moving 146 mm and stopping with almost no swing](images/crane.gif)

![Pole angle and cart position for all three crane runs](images/crane_graph.png)

*Both clips are my team's entries, recorded during the instructor's test runs. The challenge code was a team effort and isn't in this repo.*

## Hardware

- NEMA 17 stepper motor with a DRV8825 driver
- Belt-driven cart on a rail
- 600 pulse/rev rotary encoder on the pole, read as 2400 counts/rev (0.15 degrees per count)
- Arduino-compatible microcontroller board

| Signal | Pin |
|---|---|
| Step | 9 |
| Direction | 7 |
| Encoder A | 10 |
| Encoder B | 11 |

## How it works

1. **Read the pole.** Interrupts count every encoder edge, so the code always knows the pole angle.
2. **Move the cart.** Each move speeds up, cruises and slows down the same way, so runs can be compared.
3. **Record.** Time, cart position and pole angle are saved 100 or 200 times per second, then printed as CSV once the cart has stopped.
4. **Control.** For feedback runs, the cart's acceleration is set from the pole's angle and speed, 100 times per second.

Sending any key stops the cart, and feedback runs stop on their own near the end of the rail.

## What's in here

| Folder | What it does |
|---|---|
| `feedback_control` | Main program: automated test sweeps, the damping study and feedback control |
| `swing_measurement` | Moves the cart a set distance and measures the swing, plus the pole's natural period |
| `motor_limit_finder` | Finds the fastest speed and acceleration before the motor skips steps |
| `hardware_test` | Checks the motor and encoder wiring |
| `swing_up_and_balance` | Side experiment, not part of the course: code to swing the pole up and try to hold it upright |
| `balance_only` | Earlier version of that experiment, where you lift the pole by hand |

## Running it

1. Install the Arduino IDE and the **AccelStepper** library.
2. Open `feedback_control.ino`, then pick your board and upload.
3. Open the Serial Monitor at 115200 baud.
4. Let the pole hang still and send `e` to zero the encoder. With the cart at its start position, send `z` to set home.
5. Send `f60` to move the cart 60 mm and measure the swing.
6. Send `?` to see the current settings. Speed, acceleration and gains can be changed live, without re-uploading.
