# FRC cookbook: swerve

A lesson and working code that teach FRC students to tune a swerve drive chassis, first in simulation and then on a real robot. It comes from FRC Team 2635, the Lake Monsters, and other teams are welcome to copy and change it.

Part of the [FRC cookbook](https://github.com/2635Lakemonsters/frc-cookbook), where you'll find all the recipes and the order to do them in.

It is the fourth recipe in the cookbook, after the elevator, arm and shooter. It covers steering, driving, wheel slip, odometry, holding a heading and driving to a point. It is about tuning, not design, and doesn't cover path following.

It is built on CTRE's Phoenix 6 swerve code, and takes the `TunerConstants.java` that Phoenix Tuner X generates.

## Who it is for

Students who already know Java, Commands v2, Phoenix 6 and hand-tuned PID. It doesn't teach those basics.

## Where to start

| You want to | Read |
| --- | --- |
| Learn the ideas, in simulation | [The recipe](docs/SWERVE_RECIPE.md), with its [worksheet](docs/WORKSHEET.md) |
| Bring up a real chassis | [The competition checklist](docs/COMPETITION_CHECKLIST.md) |
| Rebuild the project from scratch | [The build guide](docs/BUILD_GUIDE.md) |

**The recipe is a teaching flow.** It is slow on purpose, with predictions and experiments that show why each number is what it is. Tuning a real robot is much shorter: follow the [competition checklist](docs/COMPETITION_CHECKLIST.md).

## What you need

- WPILib 2027 beta (2027.1-1), which includes Java 25
- Phoenix 6 27.0.0 beta

This is beta software. The code won't build with WPILib 2026 or run on a roboRIO. No robot and no Phoenix Pro license are needed for the simulation.

## Run it

1. Open the folder in WPILib's VS Code.
2. Press Ctrl+Shift+P and choose **WPILib: Simulate Robot Code**.
3. Follow [Start the simulator](docs/SWERVE_RECIPE.md#start-the-simulator) in the recipe.

**The robot won't move at first.** Every gain starts at 0 on purpose, and finding them is the lesson. Mentors can find the answers at the end of the build guide. Students: work them out before you look.

## Before you use it on a robot

- Replace [TunerConstants.java](src/main/java/first/robot/generated/TunerConstants.java) with the one Tuner X makes for your robot. The IDs and offsets here are placeholders.
- Enter your own numbers in [SwerveConstants.java](src/main/java/first/robot/constants/SwerveConstants.java).
- The checklist has not been run on a real robot. Start on blocks, and check each step against your own chassis.

## License

[MIT](LICENSE). The project started from a WPILib template, and [WPILib's license](WPILib-License.md) covers that code.
