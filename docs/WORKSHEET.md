# Worksheet: tune a swerve chassis

Fill this in as you work through [the recipe](SWERVE_RECIPE.md), so your numbers are in one place. It follows the recipe's steps. Write each prediction **before** you run it. Include units. Write results to three significant figures, but keep all the digits in your calculator for the next step.

In **Your calculation**, write the formula with your numbers in it. In **Result**, write what you get, with its unit.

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
| Equivalent mass of the spinning parts (guess) | 4.5 kg |
| Grip | 1.1 |

## Step 2: Steer the modules

| Quantity | Your calculation | Result |
| --- | --- | --- |
| Steering top speed (module rps) | | |
| **Steering kV** = 12 / top speed | | |

| First run: no friction | |
| --- | --- |
| Predicted speed with 1 V | |
| Predicted speed with 2 V | |
| Speed with 1 V | |
| Speed with 2 V | |
| kV (slope of the line) | |
| kS (where the line crosses the volts axis) | |

| Second run: `Steer friction (V)` = 0.3 | |
| --- | --- |
| Predicted speed with 1 V | |
| Predicted speed with 2 V | |
| Speed with 1 V | |
| Speed with 2 V | |
| kV (slope of the line) | |
| kS (where the line crosses the volts axis) | |

| Experiment | Predicted | Actual |
| --- | --- | --- |
| Steering friction 0.3, kP = 50, kS = 0: how far short? | | |
| Which kP starts to overshoot? | | |

| Gains I chose | |
| --- | --- |
| `STEER_KP` | |

## Step 3: Drive with the wheels off the floor

| Quantity | Your calculation | Result |
| --- | --- | --- |
| Drive top speed (motor rps) | | |
| **Drive kV** = 12 / top speed | | |

| First run: on blocks, no friction | |
| --- | --- |
| Predicted speed with 2 V | |
| Predicted speed with 4 V | |
| Speed with 2 V | |
| Speed with 4 V | |
| kV (slope of the line) | |
| kS (where the line crosses the volts axis) | |

| Second run: on blocks, `Drive friction (V)` = 0.2 | |
| --- | --- |
| Predicted speed with 2 V | |
| Predicted speed with 4 V | |
| Speed with 2 V | |
| Speed with 4 V | |
| kV (slope of the line) | |
| kS (where the line crosses the volts axis) | |

## Step 4: Put it on the floor

| Quantity | Your calculation | Result |
| --- | --- | --- |
| R = 12 / stall current | | |
| Kt = stall torque / stall current | | |
| Torque per volt = Kt / R | | |
| Mass each drive motor moves = (robot mass + equivalent mass of spinning parts) / number of drive motors | | |
| Effective radius at the motor = wheel radius / gear ratio | | |
| Inertia at the motor = mass each drive motor moves × (effective radius)² | | |
| **Drive kA** = inertia × 2π / torque per volt | | |

| Experiment | Predicted | Actual |
| --- | --- | --- |
| Which has the highest kA: straight, spinning, or extra mass? | | |

| Drive kA, from a 1 V step | Volts | Speed | Acceleration | kA |
| --- | --- | --- | --- | --- |
| Straight | | | | |
| Spinning | | | | |
| 20 kg extra | | | | |

### Add feedback for speed

How far below the goal is the speed, in motor rps?

| Try | Drive kP | Predicted at 1 m/s | Actual at 1 m/s | Predicted at 2 m/s | Actual at 2 m/s |
| --- | --- | --- | --- | --- | --- |
| Your gains | 0 | | | | |
| No kV | 0.1 | | | | |
| No kV | 0.4 | | | | |
| kV 10% low | 0 | | | | |
| kV 10% low | 0.2 | | | | |
| Friction 0.2 V | 0 | | | | |
| Friction 0.2 V | 0.2 | | | | |

| Question | Answer |
| --- | --- |
| Which error is the same at both speeds, and which grows? | |
| What does that say about which gain is wrong? | |

| Gains I chose | |
| --- | --- |
| `DRIVE_KP` | |

## Step 5: Don't let the wheels slip

| Quantity | Your calculation | Result |
| --- | --- | --- |
| Force per wheel before it slips = grip × robot mass × 9.81 / 4 | | |
| Motor torque at that force = force × wheel radius / gear ratio | | |
| **Slip current** = torque / Kt | | |

| Against a wall | |
| --- | --- |
| Current when the wheels break loose | |
| Limit I chose | |

| Experiment | Predicted | Actual |
| --- | --- | --- |
| Limit 120 A: odometry error at 3 m/s | | |
| Limit 40 A: odometry error at 3 m/s | | |
| Worn tread, grip 0.8, limit 40 A: odometry error at 3 m/s | | |

## Step 6: Trust the odometry

| Experiment | Predicted | Actual |
| --- | --- | --- |
| True radius 1.95 in: radius from your measurement | | |

## Step 7: Hold a heading, then drive to a point

| Experiment | Predicted | Actual |
| --- | --- | --- |
| Heading kP = 2: time to recover from a shove | | |
| Drive to a point with both kPs at 0: how far off? | | |
| Drive to a point with true radius 1.9 in: how far off, really? | | |

## Step 8: Let LQR choose kP

| Experiment | Predicted | Actual |
| --- | --- | --- |
| Which change moves LQR's kP most? | | |

Compare LQR's gains with the ones you chose in the earlier steps.

| Feedback gains | By hand | LQR | What you noticed |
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
