# Swerve checklist: competition robot

Use this to bring up a real chassis. The [recipe](SWERVE_RECIPE.md) teaches the ideas, and each step here links to the part that explains it. Both use the same code.

**Rule:** don't start a step until the one before it passes. This checklist has not been run on a real robot yet, so adjust the pass values to suit yours.

**A chassis can hurt people.** Do steps 1 to 6 on blocks, with fingers, hair and cables clear of the wheels. On the floor, keep everyone out of its way, and give one person nothing to do but watch, ready to disable.

Robot: ______________  Date: ______________  Who: ______________

## 1. Make the robot's own TunerConstants

- [ ] Every CTRE device has 27.x firmware and its own ID.
- [ ] Tuner X can see all 13 devices: 8 Talons, 4 CANcoders and the Pigeon.
- [ ] Run Tuner X's swerve project generator, and choose **Generate only TunerConstants**.
- [ ] Replace `generated/TunerConstants.java` with it. Keep our `package` line if Tuner's is different.
- [ ] **Pass:** it builds, and the tests pass. If the motors aren't an X60 and an X44, change `DRIVE_MOTOR` and `STEER_MOTOR` in `SwerveConstants.java` and the steering motor type in `SwerveSimulation.java`.

Tuner writes gains into that file too. **Our code ignores them** and uses the ones in `SwerveConstants.java`.

## 2. Enter the real numbers

In `SwerveConstants.java`. [Why these matter](SWERVE_RECIPE.md#step-4-put-it-on-the-floor)

| Value | Ours | Where to get it |
| --- | --- | --- |
| Robot mass, with battery and bumpers | | Scale |
| Moment of inertia (simulation only) | | CAD |
| Top speeds for drivers | | Start low |
| Equivalent mass of the spinning parts, `SPINNING_MASS` | | A guess. Step 8 checks the kA that comes from it |

- [ ] Calculate steering kV, drive kV and drive kA. `MyGainsTest` passes **with none skipped**. It skips any gain that's still 0.
- [ ] `STEER_KV`, `DRIVE_KV` and `DRIVE_KA` are calculated. Every other gain is 0.
- [ ] `SLIP_CURRENT` is 40 or less until step 7.
- [ ] **Pass:** two people checked every number separately.

## 3. Steering directions, on blocks

[Why](SWERVE_RECIPE.md#check-the-directions-then-measure)

- [ ] Disabled, turn each wheel by hand counterclockwise, seen from above. Its `Steer angle (deg)` goes **up**.
- [ ] Disabled, point each wheel straight ahead with a straightedge. Its angle reads **0**, within 1°.
- [ ] In **Utility** mode with `Test steer volts` at 0.5, all four turn **counterclockwise**, and `Steer speed (rps)` is positive.
- [ ] **Pass:** all three, for all four modules. If not, run the generator again. Don't go on.

## 4. Steering gains

[Why](SWERVE_RECIPE.md#add-feedback)

- [ ] Speed at 1 V: ______ At 2 V: ______ `kV = 1 / (speed2 - speed1)`, `kS = 1 - kV * speed1`
- [ ] Start with kP = 10. Double it until the wheels overshoot, buzz or shake, then go back to about half.
- [ ] **Pass:** holding the 0° and 60° buttons, every wheel gets within 2° in about a quarter of a second, and is quiet when still.

## 5. Drive directions, on blocks

[Why](SWERVE_RECIPE.md#step-3-drive-with-the-wheels-off-the-floor)

- [ ] In **Utility** mode with `Test drive volts` at 1, all four wheels point forward and roll **forward**. All four speeds are positive.
- [ ] With `Test spinning` on, the wheels make a circle that would turn the robot **counterclockwise**.
- [ ] Turn the robot by hand, disabled. `Heading (deg)` goes **up** when it turns counterclockwise.
- [ ] **Pass:** all three.

## 6. Drive kV and kS, on blocks

- [ ] Speed at 2 V: ______ At 4 V: ______ `kV = 2 / (speed2 - speed1)`, `kS = 2 - kV * speed1`
- [ ] **Pass:** kV is within about 10% of your calculation, kS is small and not negative, and the four modules agree within 5%. If one is slower, find out what's rubbing.

## 7. On the floor: slip current

[Why](SWERVE_RECIPE.md#step-5-dont-let-the-wheels-slip)

- [ ] Drive slowly in every direction, and turn. It does what the sticks say.
- [ ] Check steering kS and kP again. Carpet drags on the tires.
- [ ] On match carpet with worn-in tread, front bumper square against a solid wall. Set `Slip current (A)` to 120 for this test only.
- [ ] In **Utility** mode, raise `Test drive volts` slowly until the wheels break loose. Current: ______ A. Don't hold it there, because the motors heat up. If the wheels haven't slipped by 4 V, stop and use a grip of 1.0 to calculate it.
- [ ] Set `SLIP_CURRENT` to about 5% under that.
- [ ] **Pass:** a full-speed start doesn't screech or leave marks.

## 8. Drive kP and kA

[Why](SWERVE_RECIPE.md#add-feedback-for-speed)

- [ ] With 3 m of clear floor, hold **Z** in **Teleoperated** to point the wheels forward. Then choose **Utility**, and step `Test drive volts` to 1 from rest. `kA = (volts - kS - kV * speed) / acceleration` = ______
- [ ] Do it all again. kA = ______ If the two differ much, find out why.
- [ ] Start with drive kP = 0.05, and double it until the drive chatters. Go back to about half.
- [ ] **Pass:** in Teleoperated, hold **C** with `Test speed (m per s)` at 1, then 2. Each time the speed settles within 5% of the goal. **Make sure there's room before the 2 m/s run.**

## 9. Odometry

[Why](SWERVE_RECIPE.md#step-6-trust-the-odometry)

- [ ] Drive slowly along a tape measure for 3 m or more. By tape: ______ By `X (m)`: ______
- [ ] `new radius = old radius * tape / odometry`. Change `kWheelRadius` in `TunerConstants.java`.
- [ ] Turn the robot ten full circles. `Heading (deg)` comes back to where it started, within 5°.
- [ ] **Pass:** three more runs are each within 1%.

## 10. Heading and drive to a point

[Why](SWERVE_RECIPE.md#step-7-hold-a-heading-then-drive-to-a-point)

- [ ] Heading kP: start at 1, and raise it until the robot swings after a push. Go back to about half.
- [ ] Lower `POINT_SPEED` to 0.5. Clear the whole path. **The robot does not avoid obstacles.**
- [ ] The robot believes it starts at (0, 0) facing +X when its code starts. Put it down so that `POINT` is somewhere safe, or set the starting pose first with `resetPose`.
- [ ] Position kP: start at 1. Raise it in the same way, then raise the speed a little at a time.
- [ ] **Pass:** five runs in a row end within 3 cm of each other, also on a battery that isn't fresh.

## 11. Record it

- [ ] Final values are in `SwerveConstants.java` and `TunerConstants.java`, not only in Tuner.
- [ ] Restart the robot, and drive it once more.
- [ ] Commit the code.

| | Calculated | Final |
| --- | --- | --- |
| Steering kV | | |
| Steering kS, kP | not calculated | |
| Drive kV | | |
| Drive kA | | |
| Drive kS, kP | not calculated | |
| Slip current | | |
| Wheel radius | nominal | |
| Heading kP, position kP | not calculated | |

## In the pit

| Symptom | Check first |
| --- | --- |
| One wheel points the wrong way | **Disable.** CANcoder magnet, wiring, or a module put back in the wrong corner |
| A module spins without stopping | **Disable.** CANcoder unplugged or slipped |
| Pulls to one side | Encoder offset, a worn wheel, or one drive motor not helping. Compare the four currents |
| Autos end short or long | Tread wear: measure the wheel radius again |
| Slips more than it used to | Worn tread, or a lighter robot |
| Brownouts | Battery first, then `SLIP_CURRENT` |
| Driver's "forward" is wrong | Face the robot away from the driver, and press Back |

**If something changed,** don't tune around it:

- **Tread or wheels:** wheel radius and slip current (steps 7 and 9).
- **Robot weight:** slip current and kA (steps 7 and 8).
- **A module or CANcoder:** back to step 1 for that module, then steps 3 to 6.
- **Gearing:** back to step 1.
