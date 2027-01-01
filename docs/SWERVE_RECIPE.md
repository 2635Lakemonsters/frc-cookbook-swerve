# Recipe: tune a swerve chassis

> Read this in VS Code's preview (Ctrl+Shift+V) or on GitHub. Some other viewers show the hidden answers.

You already know how to configure a Talon FX, run it to a position or a speed, and tune PID by hand. This recipe shows where a swerve chassis's numbers come from, so you can calculate most of them before the robot exists.

This recipe is about **tuning** a chassis, not designing one. The mechanism is taken as it is. It stops at driving to a point, and doesn't cover path following.

**This is how you learn to tune a swerve chassis, not how you tune one on the day.** The recipe is slow on purpose: you predict, break things, and measure them again to see why each number is what it is.

Tuning a real robot is much shorter. You calculate what you can, check directions, measure a few values and tune the feedback, without the predictions and what-if experiments. That is the [competition checklist](COMPETITION_CHECKLIST.md). The safety checks stay.

Here you work in simulation first, and the last step moves to a real robot.

A swerve chassis looks complicated because it has eight motors. But it's only two mechanisms, four times over: **steering is a position loop, like an arm without gravity, and driving is a speed loop, like a shooter.** What's new is that the wheels push on a floor, and they can slip.

**The chassis:** four SDS MK5n modules, each with a Kraken X60 to drive, a Kraken X44 to steer and a CANcoder on the steering. A Pigeon 2 measures the heading.

For each experiment, **write down your prediction before you run it.** A wrong prediction is where you learn something. Record them, and your calculated values, on the [worksheet](WORKSHEET.md).

## Start the simulator

1. In VS Code, press Ctrl+Shift+P, choose **WPILib: Simulate Robot Code**, and accept **Sim GUI**.
2. Check that **Joystick[0]** says Keyboard 0. If it doesn't, drag **Keyboard 0** onto it from System Joysticks.
3. **Find the numbers.** The simulator has a small window titled **NetworkTables**. Make it bigger and scroll down. Open `Telemetry > Swerve` in it for what the robot reports, and `Tunables > Swerve` for values you can change while it runs. `FL`, `FR`, `BL` and `BR` are the four modules: front left, front right, back left and back right.
4. **See the field.** This is in the **NetworkTables menu**, in the bar across the top of the simulator, not in the window from step 3. Choose **Telemetry**, then **Field**. A picture of the field opens, showing where the robot *thinks* it is, and also where it really is.
5. **Make a plot.** Choose **Plot > New Plot Window**, click **Add plot**, and drag `FL > Steer angle (deg)` and `FL > Steer goal (deg)` onto it.
6. In Robot State, choose **Teleoperated**, then **Enable**. Click an empty part of the simulator window before using the keys.

| Key | Does |
| --- | --- |
| W A S D | Drive |
| E, R | Turn left, turn right |
| Z (hold) | Point the wheels forward |
| X (hold) | Point the wheels 60° to the left |
| C (hold) | Drive forward at `Test speed (m per s)` |
| V (hold) | Drive to a point |
| B | Put the robot back at the start |
| N | Shove the robot |

**Checkpoint:** a yellow box in the Joysticks window flashes when you press a key. **The robot won't move yet.** Every gain starts at 0, and you're about to find them.

Changed tunables are lost when you restart. When you like a value, copy it into [`SwerveConstants.java`](../src/main/java/first/robot/constants/SwerveConstants.java).

## Step 1: Choose your conventions

Make these decisions once, and use them everywhere:

| Decision | Here |
| --- | --- |
| Robot directions | +X is forward, +Y is left |
| Turning | Counterclockwise, seen from above, is positive. This goes for the robot and for each module |
| Steering angle | Module rotations. 0 is forward, 0.25 is left |
| Drive speed | **Motor** rotations per second (motor rps) |
| Field position | Meters from the center of the field. +X points toward the **blue** alliance wall, whichever alliance you're on |
| Field heading | 0° faces the blue wall. A blue robot facing away from its own drivers reads 180° |

**This is new in 2027.** The origin used to be a corner of the field, with +X pointing away from the blue wall. Positions and paths from older code will be wrong. Robot directions haven't changed: +X is still the front.

**Watch the drive units.** CTRE's swerve code works in motor rotations for driving, but module rotations for steering. A gain worked out in wheel rotations would be about 6 times too big.

To turn a robot speed into a motor speed:

```
motor rps = robot speed * gear ratio / (2π * wheel radius)
```

### Who does what

| File | Job |
| --- | --- |
| [`TunerConstants.java`](../src/main/java/first/robot/generated/TunerConstants.java) | What the hardware is: IDs, offsets, gear ratios. Phoenix Tuner X writes this file for a real robot |
| [`SwerveConstants.java`](../src/main/java/first/robot/constants/SwerveConstants.java) | How it behaves: masses, gains and limits. **This is the file you change** |
| [`CommandSwerveDrivetrain.java`](../src/main/java/first/robot/subsystems/CommandSwerveDrivetrain.java) | The robot code, built on CTRE's `SwerveDrivetrain` |

You ask for a chassis motion: forward, left and turning. **Kinematics** is the geometry that turns it into an angle and a speed for each wheel. CTRE's code and WPILib do that part, and you don't tune it. **What you tune is how well each wheel does what it's told.**

## Step 2: Steer the modules

### Calculate kV

**kV** is the voltage for each unit of speed. A spinning motor generates a voltage of its own that opposes the battery, and kV is mostly the price of overcoming it. At 12 V, a Kraken X44 without FOC turns freely at 7758 RPM, and the module turns once for every 26.09 motor turns.

```
kV = 12 / top speed        (top speed in module rotations per second)
```

Put your answer in `STEER_KV`, then run **WPILib: Test Robot Code**. `MyGainsTest` says if it is too high or too low. It skips any gain that is still 0.

The test doesn't move anything. It compares your number with one calculated from the motor's specifications and the gear ratio, and allows 10% either way. Passing means your arithmetic and units are right. Whether the module really behaves that way is what you measure next.

### Check the directions, then measure

Do this before using any feedback. If a direction is wrong, feedback drives the module harder the wrong way.

Start the simulator again, choose **Utility** in Robot State, and enable. The robot code now sends `Tunables > Swerve > Test steer volts` to all four steering motors, with no feedforward and no PID.

1. Set it to 1. Every module must turn **counterclockwise**, and `Steer speed (rps)` must be positive. The simulation can't get this wrong, because it uses the same constants as the robot code. A real robot can.
2. Predict the speeds at 1 V and at 2 V, using your calculated kV and no friction. Then measure them, and write both down.

**Fit a line to them.** This is the straight line from math class, y = mx + b:

```
volts = kV * speed + kS
```

Plot **speed across and volts up**. Your two measurements are two points on the line. **kV is its slope**, and **kS is where it crosses the volts axis**.

![Volts against speed: two measured points joined by a straight line. Its slope is kV, and it crosses the volts axis at kS.](images/kv-ks-line.svg)

```
kV = rise / run = (2 - 1) / (speed2 - speed1)
kS = 1 - kV * speed1        (put one point into the line, and solve for kS)
```

**kS** is the voltage it takes just to overcome friction, about the same at every speed. The simulation starts with none, so kS should be near 0. It may come out a little above or below, even slightly negative, because each speed is only a reading. Now predict the speeds with 0.3 V of friction, using the line you just fitted. It's your best information about this module. Then set `Sim > Steer friction (V)` to 0.3 and measure. Has kV changed? Does kS match?

Set the friction and `Test steer volts` back to 0.

### Add feedback

```
volts = kP * (goal angle - angle)  + kS toward the goal
```

The goal usually jumps and then stands still, so kV has little to do here. **On a position loop, kP does most of the work.** Its units are volts per module rotation of error.

**Checkpoint:** in `Tunables > Swerve`, `Steer kV` is yours and every other gain is 0. All the `Sim` values are as they started. Choose **Teleoperated** and enable.

Hold **Z**, then **X**, and watch the plot. Try each kP:

| Steer kP | A 60° step | Overshoot |
| --- | --- | --- |
| 25 | Within 2° after 0.34 s | None |
| 50 | 0.16 s | None |
| 100 | 0.10 s | 0° to 10° |
| 200 | About 0.2 s | About 20° |
| 400 | 0.2 to 0.8 s | 20° to 40° |

Above 50, no two tries are quite the same, so repeat each one a few times. Ignore the first tries after starting the simulator, when its timing is less steady. At 100 you are on the edge: one start of the simulator may show overshoot, and the next hardly any.

**Why does it overshoot?** The Talon acts on what the CANcoder last told it, and that can be 10 ms old. At full speed the module turns nearly 5 times a second, which is 18° in 10 ms. With a high kP, the Talon keeps pushing at full voltage until the *old* reading arrives at the goal. By then the module is past it.

**A way to choose:** double kP until it overshoots, then go back to about half.

### Experiment: friction

Set `Sim > Steer friction (V)` to 0.3 and leave kS at 0. Predict how far short of the goal the wheel stops with `Steer kP` at 50, then try it.

Next, predict what setting `Steer kS` to 0.3 does, and try that too. Put both back to 0.

<details>
<summary>Check your answers (try the experiment first)</summary>

| Steer kP | Stops short by |
| --- | --- |
| 25 | 4.4° |
| 50 | 2.3° |
| 100 | 1.1° |

The wheel stops where `kP * error = friction voltage`. With `Steer kS` at 0.3, the error disappears, and you didn't need more kP.

</details>

### What about kD?

Leave it at 0 for now. In simulation, kD = 1 reduces the overshoot at kP = 200, and kD = 2 nearly removes it. On a real module, kD also amplifies noise and gear backlash. Try it only if you need more kP than you can otherwise use.

### Choose your gains

Take the kP where you first saw overshoot, and **halve it**. Write it on your worksheet. Put it in `STEER_KP` in `SwerveConstants.java`, along with your `STEER_KV`. Leave `STEER_KS` and `STEER_KD` at 0, since the simulation normally has no friction. The next steps need the wheels to hold their direction.

## Step 3: Drive with the wheels off the floor

A real robot is first run up on blocks, for safety. It also makes measuring easier, because the motors only have to turn the wheels.

**Calculate kV.** A Kraken X60 without FOC turns freely at 6065 RPM at 12 V. Remember that drive speed is in motor rotations, so leave the gear ratio out. If you've done the shooter recipe, you've met this number before.

**Checkpoint:** your steering gains are in `SwerveConstants.java`. Restart, set `Sim > On blocks` to true, choose **Utility** and enable.

1. Set `Test drive volts` to 1. All four wheels must drive the robot **forward**, and all four `Drive speed (motor rps)` values must be positive. On a real robot, look at the wheels, not only at the numbers.
2. Predict the speeds at 2 V and at 4 V, using your calculated kV and no friction. Then measure them, and write both down. Fit the same line to get kV and kS, as you did for steering. This time the rise is 2 V.
3. Predict the speeds with 0.2 V of friction, using the line you just fitted. Then set `Sim > Drive friction (V)` to 0.2 and measure.

Put your kV in `DRIVE_KV`. Set the friction and the test volts to 0, and `On blocks` to false.

## Step 4: Put it on the floor

### Calculate kA

**kA** is the extra voltage for each unit of acceleration. With wheels off the floor there's hardly anything to accelerate. On the floor, the motors have to move the whole robot, so **the robot's mass is part of every drive motor's kA.**

**1. How much mass does each motor move?** The robot is 35 kg. The wheels, gears and motor rotors have to spin up too. That takes as much extra force as adding about 4.5 kg to the robot, which is called their **equivalent mass**. Four motors share the total.

You know this from a bicycle. A kilogram on the rim is harder to get going than a kilogram on the frame, because the rim has to move forward **and** spin. On the rim, 1 kg acts like about 2 kg. A part that is geared to spin faster than the wheel, like a motor's rotor, counts for much more than its weight.

<details>
<summary>Where does the 4.5 kg come from? (optional)</summary>

> A spinning part's **equivalent mass** depends on its moment of inertia, and on how much faster than the wheel it turns:
>
> ```
> equivalent mass = inertia * (gear ratio to the wheel)² / (wheel radius)²
> ```
>
> The gear ratio is squared, so fast parts count for much more. Here is one MK5n drive, with rough assumptions. CTRE and SDS don't appear to publish these inertias.
>
> | Part | Assumed inertia | Gear ratio to the wheel | Equivalent mass |
> | --- | --- | --- | --- |
> | X60 rotor | 0.0001 kg·m² | 6.027 | 1.4 kg |
> | Wheel (about 0.25 kg) | 0.00045 kg·m² | 1 | 0.17 kg |
> | Gears | Not estimated one by one | Between 1 and 6 | Perhaps 0.1 kg |
>
> That is about 1.7 kg for each module, or nearly 7 kg for four. **The rotor is most of it**, although it is much lighter than the wheel. With a rotor inertia of 0.00006 instead, the total is about 4.5 kg. So treat 4.5 kg as a guess of the right size, not a result.
>
> It matters less than it looks: 2 kg more or less changes this robot's kA by about 5%, and a heavier competition robot's by less.
>
> *End of the optional sidebar. Carry on with item 2.*

</details>

**2. How does that mass act on the motor?** The wheels and gears stand between them. For each radian the motor turns, the robot moves only

```
effective radius at the motor = wheel radius / gear ratio        (0.0508 m / 6.027)
```

That makes the mass act like a small flywheel on the motor shaft. Its **moment of inertia**, which says how hard something is to spin up, is:

```
inertia at the motor = mass each motor moves * (effective radius)²
```

<details>
<summary>What is the effective radius, and why is it squared? (optional)</summary>

> **The effective radius is the distance the robot moves for each radian the motor turns.** That is a radius, because a radian is the turn that moves a wheel's rim by exactly one radius. So a wheel of radius 5 cm moves the robot 5 cm for each radian it turns.
>
> Our motor turns 6.027 times as far as its wheel, so for each radian of the **motor**, the robot moves 0.0508 m / 6.027 = 0.0084 m. That is the radius of the wheel you could bolt **straight onto the motor shaft**, with no gearbox, and get the same motion. The robot behaves as if each motor drove it on a wheel about **17 mm across**.
>
> **Why it is squared.** Think of that small wheel as a winch drum of radius `d`, and the carpet as the rope. The motor speeds up at `α`:
>
> | | |
> | --- | --- |
> | The robot speeds up by | `a = α * d` |
> | That takes a force of | `F = m * a` |
> | Which takes a motor torque of | `torque = F * d = m * d² * α` |
>
> Compare that with `torque = J * α`, the spinning version of `F = ma`, and `J = m * d²`. The `d` appears twice: once to turn the motor's motion into the robot's, and once to turn the robot's force back into motor torque.
>
> *End of the optional sidebar. Carry on with item 3.*

</details>

**3. How much torque does each volt give?** At 12 V the motor makes 7.157 N·m at stall and draws 374.4 A.

```
R  = 12 / stall current               (the motor's resistance)
Kt = stall torque / stall current     (torque per amp)
torque per volt = Kt / R
```

**4. Put them together.**

```
kA = inertia at the motor * 2π / torque per volt
```

The 2π is there because the physics works in radians and Phoenix works in rotations. Put your answer in `DRIVE_KA` and run the tests.

Neither the mass nor the 4.5 kg has been measured. They are estimates for a bare learning chassis.

### Measure kA

`Step` in `Telemetry > Swerve` measures what happens just after the test volts change from 0. It averages from 20 to 120 ms after the step.

1. Press **B** in Teleoperated to go back to the start, then choose **Utility** and enable.
2. With the robot standing still, set `Test drive volts` to 1. Set it back to 0 after a second.
3. Read `Step > Volts`, `Speed` and `Acceleration`. Whatever voltage wasn't used for speed or friction went into accelerating:

```
kA = (volts - kS - kV * speed) / acceleration
```

Expect it to be a few percent above your calculation. A tire has to slide a tiny bit to push at all, which costs a little speed.

### Experiment: what does kA depend on?

Predict which kA is highest and which is lowest. Then measure each with a 1 V step in **Utility**, starting from rest.

| Try | Set | What it does |
| --- | --- | --- |
| Straight | Nothing extra | The robot drives forward |
| Spinning | `Tunables > Swerve > Test spinning` = true | The wheels point around a circle, so the robot turns in place |
| Extra mass | `Sim > Extra mass (kg)` = 20 | The robot is 20 kg heavier |
| On blocks | `Sim > On blocks` = true | The wheels turn in the air |
| A bigger step | `Test drive volts` = 3 instead of 1 | The same drive, pushed harder |

Change one thing at a time, and put it back before the next. Measure each at least twice. If the two differ, go to **Teleoperated**, hold **Z** to point the wheels forward, then go back to **Utility** and measure again.

<details>
<summary>Check your answers (try the experiment first)</summary>

> | Try | kA compared with driving straight |
> | --- | --- |
> | Spinning | About 20% lower |
> | Extra mass | About 45% higher |
> | On blocks | A small fraction |
> | A bigger step | Seems to be double! |
>
> - **Spinning** depends on the robot's moment of inertia, not its mass. This robot is easier to spin than to push. A robot with heavy parts at its corners could be the other way round.
> - **On blocks** is why you can't measure kA on a cart.
> - **The 3 V step** didn't change kA. The wheels slipped, so the motors sped up while the robot lagged behind, and the measurement is worthless. Step 5 is about that.
>
> *End of the answers.*

</details>

### Add feedback for speed

```
volts = kV * goal + kS + kP * (goal - speed)
```

As on a shooter, **kV does most of the work**, and kP fixes what is left over. kA does nothing here, because the code doesn't tell the Talon what acceleration it wants. You need it for step 8, and to predict how quickly the robot can respond.

**Checkpoint:** `Drive kV` is yours, `Drive kS` and `Drive kP` are 0, `Slip current (A)` is 40. (Step 5 explains the 40.) Choose **Teleoperated**, enable, and plot `FL > Drive speed (motor rps)` with `FL > Drive goal (motor rps)`.

Hold **C** to drive at `Test speed (m per s)`. Do each run at 1 m/s (goal 18.9 motor rps) and again at 2 m/s (goal 37.8). When the speed levels off, write down how far it is below the goal.

**B** puts the robot back in the middle of the field. The simulation has no walls. On a real robot, make sure it has room before you hold **C**.

With your gains, the speed should match the goal. Now break one thing at a time, predict the error at both speeds, and try it. Put it back before the next one.

| Try | Set | Then try `Drive kP` at |
| --- | --- | --- |
| No kV | `Drive kV` = 0 | 0.1, 0.4 |
| kV 10% low | `Drive kV` = 0.9 × yours | 0, 0.2 |
| Friction | `Sim > Drive friction (V)` = 0.2 | 0, 0.2 |

**Which error stays the same at both speeds, and which grows? What does that tell you about which gain is wrong?**

<details>
<summary><b>Simulated results (open after you've tried it)</b></summary>

> These are how far the speed is below the goal, in motor rps.
>
> | What's wrong | Drive kP | At 1 m/s | At 2 m/s |
> | --- | --- | --- | --- |
> | `Drive kV` = 0 | 0.1 | 10.3 | 20.5 |
> | `Drive kV` = 0 | 0.4 | 4.3 | 8.7 |
> | `Drive kV` 10% too low | 0 | 1.9 | 3.8 |
> | `Drive kV` 10% too low | 0.2 | 0.7 | 1.4 |
> | `Sim > Drive friction (V)` = 0.2 | 0 | 1.8 | 1.8 |
> | `Sim > Drive friction (V)` = 0.2 | 0.2 | 0.7 | 0.7 |
>
> The pattern tells you which gain to fix. **The same error at every speed is kS. An error that grows with speed is kV.**

</details>

Put everything back, and choose a drive kP between 0.1 and 0.4. **The simulation won't tell you when kP is too high.** It stays smooth even at 1.5, because it leaves out the slack in the gears. A real module will chatter long before that.

## Step 5: Don't let the wheels slip

A tire can only push so hard before it slides. The most it can push is

```
force = grip * weight on that wheel
```

A grip of 1.1 means a tire can push sideways with 1.1 times the weight it carries. A slipping wheel is bad twice over: it wastes power, and it makes the robot lose track of where it is.

**The motor's torque comes from its current, so the way to prevent slipping is a current limit.** The code calls it `SLIP_CURRENT`. Tuner's usual starting value is 120 A.

### Calculate it

For a 35 kg robot with a grip of 1.1:

```
force per wheel = grip * mass * 9.81 / 4
motor torque    = force per wheel * wheel radius / gear ratio
slip current    = motor torque / Kt
```

Is 120 A anywhere near right for this robot?

### Measure it

On a real robot you don't know the grip, so you measure the current directly: push against a wall until the wheels break loose.

**Checkpoint:** `Slip current (A)` is 120. Set `Sim > Against a wall` to true, choose **Utility** and enable.

Raise `Test drive volts` from 0.8 in steps of 0.2. Watch `FL > Drive current (A)` and `FL > Drive speed (motor rps)`. At first, each step raises the current and the wheels barely move. Then the current stops rising and the wheels start to spin. **The current where that happens is the slip current.** Set the limit just under it.

Set the test volts to 0 and `Against a wall` to false.

### Experiment: what does the limit buy you?

Set `Test speed (m per s)` to 3, choose **Teleoperated**, and plot `Sim > Odometry error (m)`. **Odometry** is the robot's estimate of its own position, worked out from its wheels and gyro. Hold **C** for about a second, and read the error while it is still driving. Press **B** between runs.

| `Slip current (A)` | `Sim > Grip` | Odometry error | Lowest battery voltage | Distance after 1 s |
| --- | --- | --- | --- | --- |
| 120 | 1.1 | About 0.2 m | 9 V | 2.55 m |
| 40 | 1.1 | Under 0.01 m | 10.1 V | 2.45 m |
| 30 | 1.1 | Under 0.01 m | 10.6 V | 2.29 m |
| 120 | 0.8 | About 0.4 m | 9.8 V | 2.40 m |
| 40 | 0.8 | About 0.2 m | 10.2 V | 2.41 m |
| 30 | 0.8 | Under 0.01 m | 10.6 V | 2.31 m |

Read the first two rows together. **Three times the current got the robot only about 10 cm farther**, because the tires were already pushing as hard as they could. The rest went into spinning the wheels, draining the battery and confusing the odometry.

The lower rows are the same carpet with worn tread. (The 0.8 is a guess, not a measurement.) **The limit that was right for new tread is now too high.** It also depends on the carpet and the robot's weight, so measure it again when any of those change.

**Don't trust the error after it stops.** Wheels that slip while speeding up make the odometry read too far. Wheels that slide while braking make it read too short. The two can nearly cancel, and look like accuracy.

Put the grip back to 1.1, and put your limit in `SLIP_CURRENT`.

### Watch the battery

Every motor pulls the battery's voltage down. Eight of them accelerating at once can pull it down several volts, and if it falls too far, the robot controller protects itself by cutting the motors. That's a **brownout**. A lower drive current limit is the best protection against it.

## Step 6: Trust the odometry

Without slipping, the odometry is only as good as one number: **the wheel radius.** Tread wears down, so a worn wheel really is smaller than the code believes.

### Experiment: a worn wheel

1. Set `Sim > True wheel radius (in)` to 1.95. The code still believes 2.
2. Set `Test speed (m per s)` to 1. Hold **C** for about 3 s, and let the robot stop.
3. Compare `X (m)`, which is what the robot thinks, with `Sim > True X (m)`. On a real robot you'd use a tape measure.

```
new radius = old radius * true distance / odometry distance
```

Does it give 1.95? Correct this in `kWheelRadius` in `TunerConstants.java`. It is the one number you tune there. A 2.5% error sounds small, but it is 10 cm over 4 m.

Set the radius back to 2.

The other errors come from slipping, from hitting things, and from the gyro drifting. Odometry can't notice any of them by itself. That's why robots also use cameras.

## Step 7: Hold a heading, then drive to a point

The wheels now do what they're told. The next loops sit on top of them, and tell the whole chassis what to do.

### Hold a heading

While the turn stick is centered, the code compares the heading with the one it had when you stopped turning, and turns to fix the difference:

```
turning speed = heading kP * heading error
```

**Look at the units.** The output is a speed, not a voltage. The wheels take care of the voltage. So heading kP is in rad/s per radian, and it means something simple: **the error shrinks by 63% every `1 / kP` seconds.** This is called a cascade: a slow loop giving goals to a fast one.

**Checkpoint:** your steering and drive gains and your slip current are in `SwerveConstants.java`. Restart, choose **Teleoperated** and enable. `Heading kP` is 0.

Hold **W** and tap **N** to shove the robot. The shove turns it by about 26°. Then try each value:

| Heading kP | Back within 2° after |
| --- | --- |
| 0 | Never |
| 1 | 2.6 s |
| 2 | 1.5 s |
| 4 | 0.7 s |
| 8 | 0.5 s |
| 16 | 0.8 s. It swings past and comes back |

**The outer loop must be slower than the inner one.** At 16, it asks for changes faster than the wheels can deliver them. If the heading swings, lower heading kP. Don't touch the wheel gains.

### Drive to a point

A **profile** plans the trip: speed up, cruise, slow down. At each moment it gives a place where the robot should be, and a speed it should have.

```
speed = profile speed + position kP * (where it should be - where it is)
```

The profile's speed is the feedforward, and position kP is the feedback, in m/s per meter. Heading works the same way, with its own profile and your heading kP.

**Feedforward alone first.** Set `Heading kP` and `Position kP` to 0. Press **B**, then hold **V**. The goal is 3 m forward and 1 m left, turned 90°. The robot gets within a few centimeters with no feedback at all, but its heading ends up about 8° off. So the command never finishes: it needs 3 cm and 2°.

Now predict, then try:

| Position kP | Heading kP | Result |
| --- | --- | --- |
| 1 | 1 | Arrives in 3.2 s |
| 3 | 3 | 2.7 s |
| 5 to 20 | The same | 2.6 s, which is about as fast as the profile allows |

Put `Drive kV` 10% low and `Drive kP` to 0. With no position feedback, it stops 0.33 m away. With both at 3, it arrives as if nothing were wrong. **Feedback hides a bad feedforward.** That's useful in a match and misleading while tuning, so tune from the inside out: steering, then driving, then heading, then position.

Try a shove (**N**) on the way.

**Start with both at about 3 or 4.** Higher values look fine in simulation, but a real robot has noise and backlash.

**Odometry error can't be fixed here.** The robot drives to where it *thinks* the point is. Set `Sim > True wheel radius (in)` to 1.9, like a well-worn wheel, and try again with both kPs at 3. The robot says it has arrived, within 3 cm, but it's really about 14 cm away. Compare the two robots on the field. No kP can fix this. Measuring the wheel radius does.

Set the radius back to 2.

## Step 8: Let LQR choose kP

So far you have chosen each kP by trying values. This step calculates them from your model.

### The model as a sentence

To predict what a wheel does next, you need one number: how fast it is turning. That is called the **state**. **State-space** just means writing a model as "how does the state change?" Take `volts = kV * speed + kA * acceleration` and solve it for acceleration:

```
acceleration = -(kV/kA) * speed + (1/kA) * volts
```

For driving, `kV/kA` is about 16 and `1/kA` is about 135:

- With 0 V, a motor turning at 1 rps slows at 16 rps every second.
- Each volt speeds it up by 135 rps every second.

Textbooks write this as `ẋ = Ax + Bu`: `x` is the state (speed), `ẋ` is how fast it changes, `u` is the input (volts), `A` is -16 and `B` is 135.

**Steering needs two numbers in its state,** angle and speed, because it has to stop in the right place. That's why it can have two gains: kP acts on the angle error, and kD on the speed error. The [arm recipe](https://github.com/2635Lakemonsters/frc-cookbook-arm) goes through a two-number state slowly.

### LQR: a way to choose the gains

LQR stands for "linear-quadratic regulator". The idea is to keep score. At every moment there are penalty points for being off target, and for using voltage. You choose what counts as "too much" of each:

```java
LQR_ANGLE_ERROR = 5 / 360.0; // steering: 5 degrees, in module rotations
LQR_TURN_ERROR = 1.0;        // steering: module rps
LQR_SPEED_ERROR = 4.0;       // driving: motor rps, about 0.2 m/s
LQR_VOLTS = 6.0;             // V, half the battery
```

LQR finds the gains with the lowest total score. It also has to be told how old a measurement can be. The program prints the answers when it starts: **steering kP = 123 and kD = 0.39, driving kP = 0.84.** Compare the steering kP with the one you found by hand.

### Experiment: what does the answer depend on?

Predict which change matters most. To try one, change the constant, or the `0.010` or `0.005` in the constructor of `CommandSwerveDrivetrain.java`, and restart.

| Change | Steering kP | Driving kP |
| --- | --- | --- |
| None | 123 | 0.84 |
| Halve the allowed error (`LQR_ANGLE_ERROR`, `LQR_SPEED_ERROR`) | 193 | 1.16 |
| Halve `LQR_VOLTS` | 107 | 0.49 |
| Measurements 20 ms old | 91 | 0.29 |

**LQR is only as good as its model.** This one knows nothing about gear backlash or slipping tires. Its drive kP is higher than a real module is likely to accept. Treat it as an upper limit to work toward, not a value to type in.

## Step 9: Move to the real robot

This part has not been tested on hardware. The simulation leaves out most friction, gear backlash, sensor noise, tires that scrub as they steer, and a floor that isn't flat.

**Before enabling**

- Replace `TunerConstants.java` with the one Tuner X makes for your robot.
- Weigh the robot, and put its mass in `SwerveConstants.java`.
- Put the robot on blocks, with all four wheels clear of everything.
- Leave every gain at 0 except the ones you calculated.
- Give one person nothing to do but watch, ready to disable.

The [competition checklist](COMPETITION_CHECKLIST.md) has these steps in a form you can tick off, with a pass test for each.

**Then, in this order**

1. **Directions, on blocks.** Test steer volts, then test drive volts, as in steps 2 and 3. Look at every wheel.
2. **Steering kS and kP, on blocks, then again on the floor.** A tire that has to scrub against carpet needs more voltage than one in the air. Use the floor values.
3. **Drive kV and kS, on blocks.** Expect kV to be close to your calculation. If it is more than about 10% out, check the units and look for something rubbing.
4. **Slip current, against a wall,** on the carpet you'll drive on. Do this before driving fast.
5. **kA, on the floor,** with a 1 V step and a few meters of room. The difference between your measurement and your calculation tells you how good the mass estimates are:

   ```
   mass = 4 * kA * torque per volt / (2π * (effective radius)²)
   ```

   Subtract the weight you measured on a scale. What's left is `SPINNING_MASS`.
6. **Wheel radius,** by driving 3 m or more slowly, and measuring with a tape.
7. **Heading, then position.** Start at about a quarter of the simulated gains, and at low speed.

Write down the predicted and measured value for each. The differences tell you what your model is missing.

## What goes wrong

| What you see | Likely cause |
| --- | --- |
| A module spins and won't stop | Steering motor and CANcoder disagree about direction. Disable |
| One wheel fights the others | That module's drive direction or encoder offset is wrong. Disable |
| Drives straight, but turns the wrong way or not at all | Module positions or IDs are swapped |
| Wheels stop a little short of their angle | Steering kS |
| Wheels buzz or shake while standing still | Steering kP or kD too high |
| Slow at every speed by the same amount | Drive kS |
| Slower than asked, more so at high speed | Drive kV |
| Screeches when it starts, and odometry reads too far | `SLIP_CURRENT` too high |
| Odometry is always off by the same percentage | Wheel radius |
| Curves while driving straight | An encoder offset, or one worn wheel |
| Swings back and forth around its heading | Heading kP too high |
| "Forward" is the wrong way for the driver | Reset forward, with the robot facing away from the driver |
| Drives to the wrong place, confidently | It didn't know where it started, or the wheels slipped |

## Check yourself

1. You add 10 kg to the robot. Which of steering kV, drive kV, drive kA and slip current change?
2. The robot is 1.5 motor rps slow at 1 m/s and also at 2 m/s. Which gain do you look at?
3. Why can't you measure drive kA on blocks?
4. The heading swings back and forth, though each wheel follows its goal well. What do you change?
5. A robot drives 5.0 m by its own odometry, and 4.8 m by tape measure. What are the two likely causes, and how would you tell them apart?

<details>
<summary>Answers</summary>

1. Drive kA and the slip current both rise. The kVs depend only on the motors and gears. (In a real robot, steering kS may rise too, because the tires scrub harder.)
2. kS, because the error is the same at both speeds.
3. The motors would only be accelerating the wheels, not the robot.
4. Lower heading kP. The inner loops are fine, and the outer one is asking for too much.
5. The wheel radius is set too large, or the wheels slipped. Drive it again slowly. Slipping goes away, and a wrong radius doesn't.

</details>
