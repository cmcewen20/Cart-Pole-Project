# Cart-Pole

![The pole swinging up from hanging and spinning over the top](images/spin.gif)

Arduino code for a cart-pole: a motorized cart on a rail with a free-swinging pole on top. The goal is to swing the pole up from hanging and hold it upright by moving the cart underneath it.

Built on the cart-pole rig from MECH 302 at Queen's University, where I worked in a team of four.

## The rig running

These clips are my team's entries in two course challenges, recorded during the instructor's test runs. The challenge code was a team effort and isn't in this repo.

**Spin:** starting from hanging still, the cart pumps the pole until it goes over the top. It got there in about 3.3 seconds.

![Pole angle and cart position during the spin run](images/spin_graph.png)

**Crane:** move the cart to a target and stop without leaving the load swinging. On this 146 mm move, the cart stopped in 1.35 seconds with less than half a degree of swing left.

![The cart moving 146 mm and stopping with almost no swing](images/crane.gif)

![Pole angle and cart position for all three crane runs](images/crane_graph.png)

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
2. **Swing up.** The controller compares the pole's energy to the energy it needs to reach the top, then moves the cart to add more.
3. **Catch.** When the pole is close to upright and moving at the right speed, it switches to balancing.
4. **Balance.** The cart's acceleration is set from the pole angle, pole speed, cart position and cart speed, 200 times per second.

It stops on its own if the cart gets too close to the end of the rail. Sending any key also stops it.

## What's in here

| Folder | What it does |
|---|---|
| `swing_up_and_balance` | Main program: swing-up, catch and balance |
| `feedback_control` | Automated test sweeps, a damping study (21 runs for each pendulum weight), and feedback control that changes how the hanging pole swings |
| `swing_measurement` | Moves the cart a set distance and measures the swing, plus the pole's natural period |
| `balance_only` | Earlier version: lift the pole by hand and it takes over |
| `motor_limit_finder` | Finds the fastest speed and acceleration before the motor skips steps |
| `hardware_test` | Checks the motor and encoder wiring |

## Running it

1. Install the Arduino IDE and the **AccelStepper** library.
2. Open `swing_up_and_balance.ino`, then pick your board and upload.
3. Open the Serial Monitor at 115200 baud.
4. Let the pole hang still and send `e` to zero the encoder.
5. Send `w` to swing up, or `B` to balance after lifting the pole by hand.
6. Send `?` to see the current settings. Gains can be changed live, without re-uploading.
