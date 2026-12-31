# FRC cookbook: swerve

The fourth recipe in a cookbook that teaches FRC students to control mechanisms, working in simulation before real hardware. It follows the structure of the shooter recipe (`../frc-cookbook-shooter`).

- `docs/SWERVE_RECIPE.md`: the teaching track, a student lesson in simulation
- `docs/WORKSHEET.md`: a blank sheet for the recipe's calculations, predictions and results. Keep its given values and experiments matching the recipe, and never fill in answers
- `docs/COMPETITION_CHECKLIST.md`: the competition track, for bringing up a real robot. It uses the same code and the same order, and links to the recipe for explanations. Keep its links to recipe headings working
- `docs/BUILD_GUIDE.md`: how to recreate the project from scratch, for teaching

**When code changes, update all the documents.** The recipe quotes gains and simulated results, so rerun the experiments if the mechanism, gains or simulation change.

## Scope

The recipe is about **tuning** a chassis, not designing one. It stops at driving to a point: no path following. The code is for teaching and also for the competition robot, so it must be safe on a real robot as well as readable.

The first hardware is a temporary learning chassis: SDS MK5n, Kraken X60 drive, Kraken X44 steer, CANcoders, Pigeon 2. Background is in `c:\dev\cookbook-swerve-handoff.md`.

## Who it is for

Students who know Java, Commands v2, Phoenix 6 and hand-tuned PID. They do not know where kV and kA come from, or state-space and LQR. Don't re-teach the basics. Introduce maths only when the mechanism needs it, in plain words before symbols.

The team only ever drives on carpet, in practice and in competition. Don't use slippery floors as examples. Lower grip means worn tread.

Order of ideas: conventions, steering, driving on blocks, driving on the floor, slip, odometry, heading and position, LQR, hardware. Always tune from the inside out.

## Versions

- WPILib 2027 beta, Java 25. Packages are `org.wpilib...`. Check the installed sources in `C:\Users\Public\wpilib\2027` instead of relying on memory.
- **Commands v2** (`org.wpilib.command2`). Don't add Commands v3.
- Phoenix 6 27 beta. No PathPlanner or Choreo: they had no version for this beta.

## Conventions

- Robot: +X is the front, +Y left, counterclockwise positive.
- Field (new in 2027): (0, 0) is the center, and +X points toward the blue alliance wall for both alliances.
- Steering is in module rotations. **Drive gains are in motor rotations**, because CTRE's swerve code uses them that way.
- `TunerConstants` says what the hardware is, and keeps the layout and names Tuner X generates, so a generated file can replace it. `CommandSwerveDrivetrain` keeps its name for the same reason. Everything else is in `SwerveConstants`.
- `CommandSwerveDrivetrain` puts our gains, `RemoteCANcoder` and voltage control in place of whatever Tuner wrote.
- The team has no Phoenix Pro license. CTRE's ready-made swerve requests always ask for FOC, so `CommandSwerveDrivetrain` sends its own with `withEnableFOC(false)`. That also makes the simulated current match WPILib's motor figures.
- `CommandSwerveDrivetrain` is robot code and must not refer to simulation. `SwerveSimulation` is the only simulation class.
- `SwerveSimulation` must call `setMotorType(KrakenX44)` on the steering motors. Without it, the simulated Talon assumes an X60, gets its current wrong, and the module runs away.
- All gains in `SwerveConstants` are 0 on purpose. The student finds them, and `MyGainsTest` checks kV and kA. Don't fill them in, or put the answers in the recipe before the student needs them. The answers are in the build guide's mentor notes.
- `ROBOT_MASS`, `ROBOT_INERTIA`, `SPINNING_MASS`, `STEER_INERTIA`, the grip and `kCoupleRatio` are estimates. Say so wherever it matters.
- Keep the code short and readable. It is teaching material.

## Commands

Set `JAVA_HOME` to `C:\Users\Public\wpilib\2027\jdk\25` first when using a terminal outside WPILib's VS Code.

- Build: `./gradlew build`
- Test: `./gradlew test` (about 30 seconds)
- Simulate: `./gradlew run`, or **WPILib: Simulate Robot Code**

Close the simulator before building. The Phoenix simulation runs in real time, so tests can't fast-forward it, and only one drivetrain can exist in a program, so the tests share one `SwerveBench`. "CAN message is stale" warnings during tests are harmless.
