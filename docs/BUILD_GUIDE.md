# Build guide: recreate this project from scratch

This is for a mentor walking a student through the project, or a student working alone. Keep the finished project open in a second window as the answer key. The [recipe](SWERVE_RECIPE.md) explains the control ideas; this guide covers building the code.

Every stage ends with a checkpoint. Don't go on until it passes.

**Versions used:** WPILib 2027.1-1 beta, Phoenix 6 27.0.0-beta-1, Java 25 (included with WPILib), Commands v2. This is beta software, so names and menus may change before the season.

> **How the original was made:** by copying the structure of the shooter recipe, and writing `TunerConstants.java` by hand in the layout Tuner X uses, because there was no robot yet. All the tests also pass with a file from CTRE's own generator, taken from their example project, after renaming its motor types and changing its Pigeon 3 to a Pigeon 2.

## Stage 1: Create the empty project

1. Install WPILib 2027, and open the VS Code that comes with it.
2. Press Ctrl+Shift+P and choose **WPILib: Create a new project**.
3. Choose **Template**, then **Java**, then **Command v2 Robot**.
4. Pick a folder, name the project `frc-cookbook-swerve`, enter your team number, and generate it.
5. Open the project when VS Code offers.

**Checkpoint:** `vendordeps` contains `CommandsV2.json`, and your code is in `src/main/java/first/robot`.

## Stage 2: Add Phoenix 6

1. Connect to the internet.
2. Click the WPILib logo in the bar at the left of VS Code to open the Dependency Manager.
3. Find **CTRE-Phoenix (v6)** and click **Install**. Choose the regular version, not the replay one.
4. Run **WPILib: Build Robot Code**.

**Checkpoint:** `vendordeps` has a file starting with `Phoenix6-`, and the build ends with `BUILD SUCCESSFUL`.

## Stage 3: Clear out the example code

1. Delete the `commands` folder, `subsystems/ExampleSubsystem.java` and `Constants.java`.
2. Replace `Robot.java` with a `TimedRobot` whose `robotPeriodic()` calls `CommandScheduler.getInstance().run()`.

**Checkpoint:** it builds, and **WPILib: Simulate Robot Code** opens the simulator. Close it before you change code.

## Stage 4: Describe the hardware

**With a robot:** connect Tuner X to it, run the swerve project generator, and choose **Generate only TunerConstants**. It needs all the real devices on one CAN bus, with 27.x firmware. No Phoenix Pro license is needed.

**Without a robot:** copy `generated/TunerConstants.java` from the finished project.

It won't build until stage 7, because it refers to `CommandSwerveDrivetrain`.

**Ask the student:** which of these numbers could the generator measure, and which did somebody have to type in?

## Stage 5: Describe the behavior

Create `constants/SwerveConstants.java` and `constants/DriverConstants.java`. Before typing any numbers, agree on units and directions. Leave every gain at 0.

**Ask the student:** where would each number come from on a real robot?

## Stage 6: Calculate the model

1. Copy `subsystems/SwerveModel.java` from the finished project. It is the answer key for the gains, so students shouldn't study it yet.
2. Copy `SwerveModelTest.java` into `src/test/java/first/robot/subsystems`. You'll run it in the next stage.

## Stage 7: Write the drivetrain

Create `subsystems/CommandSwerveDrivetrain.java`. Build it in this order:

1. The constructor and `withOurSettings()`, which puts our gains in place of Tuner's.
2. `request`, the one thing CTRE's code asks for over and over: "what should the modules do now?"
3. `driveRobot()`. It uses kinematics to turn a chassis motion into four wheel motions.
4. `applyTestVolts()` and `pointWheels()`.
5. `driveField()`, and the `drive()` command with its heading hold.
6. `StepTimer`, `periodic()` and the tunables.
7. `DriveToPoint.java`.

This is the code that runs on the robot. It contains nothing about simulation.

**Ask the student:** why does `driveField()` need the gyro, when `driveRobot()` doesn't?

**Checkpoint:** it builds, and the three tests in `SwerveModelTest` pass.

> **Why not use CTRE's ready-made requests?** They always ask for FOC, which needs a Phoenix Pro license. On a real robot without one, the Talon ignores that. In simulation it doesn't, and its currents would be about 25% out. Writing our own also shows the kinematics in a few lines.

## Stage 8: Write the simulated chassis

Create `subsystems/SwerveSimulation.java`. The heart of it is `update()`, which goes around a loop:

1. Ask every simulated Talon what voltage it is applying.
2. Work out each tire's push on the floor. It depends on how fast the tire is sliding, and it has a maximum.
3. Add up the four pushes, and move the robot.
4. Tell the Talons, CANcoders and gyro what they would have seen.

**Ask the student:** how can a wheel push the robot sideways? (It resists sliding across its own direction as well as along it.)

> **Don't leave out `setMotorType(KrakenX44)`.** A simulated Talon assumes it is an X60. It then works out the wrong current for an X44, its current limit pushes the voltage *up*, and the module spins at full speed forever. CTRE's own swerve simulation has this problem in 27.0.0-beta-1, where it looks like a steering kP that is too high.

## Stage 9: Connect everything

Fill in `Robot.java`: create the drivetrain, call `measure()` every 5 ms, bind the controls, and create the simulation only when `isSimulation()` is true.

Copy `simgui-ds.json`, which sets up the keys. Then add `SwerveBench.java`, `SwerveTest.java` and `MyGainsTest.java`. `SwerveBench` is mostly plumbing, so copying it is fine.

**Checkpoint:** run the tests. Thirteen pass. The three in `MyGainsTest` are skipped, because the gains are still 0. Warnings about stale CAN messages are harmless here.

## Stage 10: Run it

Run **WPILib: Simulate Robot Code**. The terminal should show:

```
LQR suggests: steer kP = 123, kD = 0.39
LQR suggests: drive kP = 0.84
```

Messages like `Default simulationPeriodic() method... Override me!` are harmless.

**Checkpoint:** in Utility mode, setting `Test steer volts` to 1 turns the modules. In Teleoperated, nothing moves, because every gain is still 0. Now start the recipe at step 1.

## Mentor notes: the answers

The recipe leaves these for the student to find. `MyGainsTest` accepts anything within 10%.

| Value | Measured in simulation | Calculated |
| --- | --- | --- |
| Steering kV | 1 V gives 0.414 rps and 2 V gives 0.832, so `1 / 0.418 = 2.39` | `7758 / 60 / 26.09 = 4.96 rps`, so `12 / 4.96 = 2.42` (2.40 in the code, which allows for the motor's no-load current) |
| Steering kS, with friction 0.3 | 0.289 and 0.707 rps give kV 2.39 and kS 0.31 | |
| Drive kV | 2 V gives 16.9 rps and 4 V gives 33.9, so 0.118 | `12 / 101.1 = 0.1187` (0.1181 in the code) |
| Drive kS, with friction 0.2 | 15.2 and 32.2 rps give kV 0.118 and kS 0.20 | |
| R, Kt, torque per volt | | `0.0321 Ω`, `0.0191 N·m/A`, `0.596 N·m/V` |
| Mass per motor | | `39.5 / 4 = 9.88 kg` |
| Effective radius at the motor | | `0.0508 / 6.027 = 0.00843 m` |
| Inertia at the motor | | `9.88 * 0.00843² = 7.0e-4 kg·m²` |
| Drive kA, straight | 0.0079 | `7.0e-4 * 2π / 0.596 = 0.0074` |
| Drive kA, spinning | 0.0065 | 0.0061 |
| Drive kA, 20 kg extra | 0.0115 | 0.0111 |
| Drive kA, on blocks | 0.0012. Too quick to measure well | 0.0008 |
| Slip current | Stops rising at 41.6 A, at about 1.5 V | `94.4 N * 0.00843 / 0.0191 = 41.6 A` |

Good gains in simulation: steering kP 50 to 100, drive kP 0.1 to 0.4, slip current 40 A, heading kP 4 to 8, position kP 3 to 5.

## Where the simulation is guessing

| Value | Used | Why it's uncertain |
| --- | --- | --- |
| `ROBOT_MASS` | 35 kg | A guess for a bare learning chassis. A competition robot is much heavier |
| `ROBOT_INERTIA` | 4 kg·m² | A guess that goes with that mass |
| `SPINNING_MASS` | 4.5 kg | Includes the motor rotors, for which we found no published figure |
| `STEER_INERTIA` | 0.01 kg·m² | Not measured. It hardly matters, because the module is so quick |
| Grip | 1.1 | Depends on tread, carpet and wear |
| `SLIP_SPEED` | 0.03 m/s | How sharply a tire goes from gripping to sliding |
| `kCoupleRatio` | 3.86 | Estimated from the gears. Tuner X measures it |
| Shove | 300 N·m for 0.1 s | Chosen to turn the robot enough to see |

It assumes the weight is shared equally by the four wheels, so nothing shifts when the robot accelerates. It has no gear backlash, no tire scrub while steering and no sensor noise.

## If you get stuck

| Problem | Try |
| --- | --- |
| Build can't delete or replace a file | Close the simulator and build again |
| Phoenix can't be found | Connect to the internet and build again |
| `TalonFX_Integrated` can't be found | It was renamed: use `TalonFX_Integrated_KrakenX60` or `_KrakenX44` |
| "Pigeon type does not match" | Set the same kind of Pigeon in `DrivetrainConstants` and in `TunerSwerveDrivetrain` |
| "still uses legacy 'wpilibYear'" | A vendor library in `vendordeps` is too old for this WPILib. Remove it |
| Keys do nothing, and no yellow box flashes | Check that Keyboard 0 is on Joystick[0], the robot is enabled in Teleoperated, and the simulator window is selected |
| Nothing moves in Teleoperated | Expected until the gains are set |
| A simulated module spins forever | `setMotorType` is missing or wrong |
| `Step` values don't change | The robot must be still, and the test volts must go from 0 to something else |
