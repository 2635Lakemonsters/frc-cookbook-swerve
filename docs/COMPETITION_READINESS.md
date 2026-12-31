# Swerve: from base code to competition-ready

As of December 31, 2026.

The swerve recipe code is a sound base for the drivetrain, but it is not yet a competition program. It has never run on real hardware.

| It has | It lacks |
| --- | --- |
| CTRE’s swerve library and odometry | Real CAN IDs and encoder offsets (placeholders now) |
| Field-relative driving with alliance-aware “forward” | Any autonomous routine |
| Heading hold, wheel lock, drive to a point | Path following and obstacle avoidance |
| Current limits and stop on disable | Vision (CTRE’s method for it is there, unused) |
| Tuning recipe, checklist, simulation and tests | Device fault alerts |

## Work to do

The areas are listed roughly in the order to tackle them. Safety and hardware come before any new feature.

### 1. Safety, before driving outside tuning

| Work | Done when |
| --- | --- |
| Remove the tuning buttons from teleop, or put them behind a tuning switch. C drives straight ahead and V drives to a placeholder point. | No driver button can start a test move in a match |
| Limit the speed of drive-to-point’s position correction | A large pose error cannot command a sudden fast move |
| Give drive-to-point a way to give up (timeout) | It stops by itself if it cannot reach the point |

### 2. Real hardware

| Work | Done when |
| --- | --- |
| Generate TunerConstants with Tuner X | IDs, offsets and directions match the robot |
| Run the [competition checklist](COMPETITION_CHECKLIST.md) on the learning chassis | Every step passes, and the checklist is corrected where it was wrong |
| Repeat the on-floor steps on the competition robot | Mass, slip current, drive kA, wheel radius and gains are measured on it |

### 3. Driving

| Work | Done when |
| --- | --- |
| Tune driver controls: deadband, stick curve, slow mode, top speeds | The drive team signs off |
| Test brownout behavior with all mechanisms running | A full practice match has no brownouts |

### 4. Autonomous and path following

| Work | Done when |
| --- | --- |
| Choose a path follower. PathPlanner and Choreo had no release for this beta on December 30. | One is chosen, or we decide to extend drive-to-point |
| Set the starting pose for each autonomous | The pose is right before the robot first moves |
| Mirror or rotate paths and points for each alliance | The same routine works as red and as blue |
| Build an autonomous chooser and the routines (needs the game) | Each routine passes repeated runs on carpet |
| Coordinate driving with the other mechanisms | Actions start at the right place on the path |
| Plan around obstacles. Nothing avoids them now. | Every path is checked against the field |

### 5. Vision

| Work | Done when |
| --- | --- |
| Choose cameras and software, and check they support this beta | A camera reports a pose on the robot |
| Mount and calibrate the cameras | Reported poses match tape-measure positions |
| Feed poses to `addVisionMeasurement`, with timestamps on CTRE’s clock | The estimate stays correct while the robot moves |
| Convert to 2027 field coordinates, with (0, 0) at the center | Poses are right for both alliances |
| Reject bad readings and set how much to trust the rest | A false reading does not jerk the robot |
| Handle heading corrections in heading hold | The robot does not turn by itself after a correction |
| Define what happens if a camera fails | The robot still drives and scores by hand |

### 6. Match reliability

| Work | Done when |
| --- | --- |
| Add alerts for a missing or faulted motor, CANcoder or gyro | The drive team sees the fault before the match |
| Confirm that robot and CTRE logs are saved | We can replay what happened in a match |
| Write a pit check: wheels, offsets, tread, CAN, battery | It is done before every match |

## Decisions to make

- [ ] Which items must be ready for our first competition, and which can follow?
- [ ] Which items do students build, and who mentors each one?
- [ ] Path follower: wait for PathPlanner or Choreo, or write something simpler?
- [ ] Vision: which camera hardware, and is it in the budget?
- [ ] When does the competition robot’s chassis become available for tuning?
- [ ] Which code must be public before Kickoff (January 9, noon Eastern) for us to reuse it?
