# Worksheet: tune a swerve chassis

Fill this in as you work through [the recipe](SWERVE_RECIPE.md), so your numbers are in one place. Write each prediction **before** you run it. Include units. Write results to three significant figures, but keep all the digits in your calculator for the next step.

Name: ______________________    Date: ______________

## Given

| Quantity | Value |
| --- | --- |
| Steering motor | Kraken X44, one per module |
| Free speed (12 V, no FOC) | 7758 RPM |
| Steering gear ratio | 26.09 : 1 |
| Drive motor | Kraken X60, one per module |
| Free speed (12 V, no FOC) | 6065 RPM |
| Stall torque | 7.157 N·m |
| Stall current | 374.4 A |
| Drive gear ratio | 6.027 : 1 |
| Wheel radius | 0.0508 m (2 in) |
| Robot mass (estimate) | 35 kg |
| Extra mass the spinning parts feel like (guess) | 4.5 kg |
| Grip | 1.1 |

## Calculate

In **Your calculation**, write the formula with your numbers in it. In **Result**, write what you get, with its unit.

| Quantity | Your calculation | Result |
| --- | --- | --- |
| Steering top speed (module rps) | | |
| **Steering kV** = 12 / top speed | | |
| Drive top speed (motor rps) | | |
| **Drive kV** = 12 / top speed | | |
| R = 12 / stall current | | |
| Kt = stall torque / stall current | | |
| Torque per volt = Kt / R | | |
| Mass per motor | | |
| Distance per radian = wheel radius / gear ratio | | |
| Inertia at the motor | | |
| **Drive kA** = inertia × 2π / torque per volt | | |
| Force per wheel before it slips | | |
| Motor torque at that force | | |
| **Slip current** = torque / Kt | | |

## Measure

| Steering | No friction | `Steer friction (V)` = 0.3 |
| --- | --- | --- |
| Speed with 1 V | | |
| Speed with 2 V | | |
| kV = 1 / (speed2 − speed1) | | |
| kS = 1 − kV × speed1 | | |

| Driving, on blocks | No friction | `Drive friction (V)` = 0.2 |
| --- | --- | --- |
| Speed with 2 V | | |
| Speed with 4 V | | |
| kV = 2 / (speed2 − speed1) | | |
| kS = 2 − kV × speed1 | | |

| Drive kA, from a 1 V step | Volts | Speed | Acceleration | kA |
| --- | --- | --- | --- | --- |
| Straight | | | | |
| Spinning | | | | |
| 20 kg extra | | | | |

| Against a wall | |
| --- | --- |
| Current when the wheels break loose | |
| Limit I chose | |

## Experiments

| Step | Experiment | Predicted | Actual |
| --- | --- | --- | --- |
| 2 | Steering friction 0.3, kP = 50, kS = 0: how far short? | | |
| 2 | Which kP starts to overshoot? | | |
| 4 | Which has the highest kA: straight, spinning, or extra mass? | | |
| 4 | kV 10% low, kP = 0: error at 1 m/s and at 2 m/s | | |
| 4 | Drive friction 0.2, kP = 0: error at 1 m/s and at 2 m/s | | |
| 5 | Limit 120 A: odometry error at 3 m/s | | |
| 5 | Limit 40 A: odometry error at 3 m/s | | |
| 5 | Worn tread, grip 0.8, limit 40 A: odometry error at 3 m/s | | |
| 6 | True radius 1.95 in: radius from your measurement | | |
| 7 | Heading kP = 2: time to recover from a shove | | |
| 7 | Drive to a point with both kPs at 0: how far off? | | |
| 7 | Drive to a point with true radius 1.9 in: how far off, really? | | |
| 8 | Which change moves LQR's kP most? | | |

## Feedback gains

| | By hand | LQR | What you noticed |
| --- | --- | --- | --- |
| Steering kP | | | |
| Drive kP | | | |
| Heading kP | | not used | |
| Position kP | | not used | |

## Final values for `SwerveConstants.java`

| STEER_KV | STEER_KS | STEER_KP | STEER_KD |
| --- | --- | --- | --- |
| | | | |

| DRIVE_KV | DRIVE_KA | DRIVE_KS | DRIVE_KP |
| --- | --- | --- | --- |
| | | | |

| SLIP_CURRENT | HEADING_KP | POSITION_KP |
| --- | --- | --- |
| | | |
