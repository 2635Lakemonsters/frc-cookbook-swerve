package first.robot.subsystems;

import static first.robot.constants.SwerveConstants.*;

import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

/**
 * Drives in a straight line to a point on the field, turning on the way. It does NOT avoid obstacles.
 *
 * <p>Two profiles say where the robot should be at each moment: one along the line, one for the
 * heading. Their speeds are the feedforward. HEADING_KP and POSITION_KP fix what is left over.
 */
class DriveToPoint extends Command {
  private final CommandSwerveDrivetrain drivetrain;
  private final Pose2d goal;
  private final Timer timer = new Timer();

  private Pose2d start;
  private Translation2d direction; // one meter long, from the start toward the goal
  private TrapezoidProfile line;
  private TrapezoidProfile turn;

  DriveToPoint(CommandSwerveDrivetrain drivetrain, Pose2d goal) {
    this.drivetrain = drivetrain;
    this.goal = goal;
    addRequirements(drivetrain);
    setName("Drive to point");
  }

  @Override
  public void initialize() {
    start = drivetrain.getPose();
    var path = goal.getTranslation().minus(start.getTranslation());
    double distance = path.getNorm();
    direction = distance > 0.001 ? path.div(distance) : Translation2d.ZERO;
    double angle = goal.getRotation().minus(start.getRotation()).getRadians(); // the short way

    // Start from the speed the robot already has, so it doesn't jerk.
    var now = drivetrain.getStateCopy().Velocity.toFieldRelative(start.getRotation());
    double speed = now.vx * direction.getX() + now.vy * direction.getY();

    line = profile(POINT_SPEED, POINT_ACCELERATION, speed, distance);
    turn = profile(POINT_TURN_SPEED, POINT_TURN_ACCELERATION, now.omega, angle);
    drivetrain.getField().getObject("Goal").setPose(goal);
    timer.restart();
  }

  private static TrapezoidProfile profile(
      double maxSpeed, double maxAcceleration, double speed, double distance) {
    return TrapezoidProfile.generate(
        new TrapezoidProfile.Constraints(maxSpeed, maxAcceleration),
        new TrapezoidProfile.State(0, speed),
        new TrapezoidProfile.State(distance, 0));
  }

  @Override
  public void execute() {
    var alongLine = line.sampleAt(timer.get());
    var alongTurn = turn.sampleAt(timer.get());

    // Where the robot should be now
    var place = start.getTranslation().plus(direction.times(alongLine.position));
    var heading = start.getRotation().plus(Rotation2d.fromRadians(alongTurn.position));

    // Feedforward, plus a correction for being somewhere else
    drivetrain.driveField(
        direction.times(alongLine.velocity).plus(drivetrain.moveToward(place)),
        alongTurn.velocity + drivetrain.turnToward(heading));

    var error = place.minus(drivetrain.getPose().getTranslation());
    Telemetry.log("Swerve/Point/Position error (m)", error.getNorm());
    Telemetry.log(
        "Swerve/Point/Heading error (deg)",
        heading.minus(drivetrain.getPose().getRotation()).getDegrees());
  }

  @Override
  public boolean isFinished() {
    var error = goal.minus(drivetrain.getPose());
    return timer.hasElapsed(Math.max(line.duration(), turn.duration()))
        && error.getTranslation().getNorm() < POSITION_TOLERANCE
        && Math.abs(error.getRotation().getRadians()) < HEADING_TOLERANCE;
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
  }
}
