package first.robot.constants;

import first.robot.generated.TunerConstants;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;

/**
 * Every number that describes how the chassis behaves. What it is made of (IDs, offsets, gear ratios,
 * positions) is in {@link TunerConstants}.
 *
 * <p>Conventions, used everywhere in this project:
 *
 * <ul>
 *   <li>+X is forward and +Y is left. Turning counterclockwise, seen from above, is positive.
 *   <li>Steering is in module rotations: 0 points forward, 0.25 points left.
 *   <li>Drive speed is in MOTOR rotations per second (rps), because that is what CTRE's swerve code
 *       uses for its drive gains. Robot speed is in m/s.
 *   <li>Current limits are for each motor.
 * </ul>
 *
 * <p>Search for TODO to find every value to replace with your own.
 */
public final class SwerveConstants {
  // --- From TunerConstants. All four modules are the same. ---
  public static final double DRIVE_GEARING = TunerConstants.FrontLeft.DriveMotorGearRatio;
  public static final double STEER_GEARING = TunerConstants.FrontLeft.SteerMotorGearRatio;
  public static final double WHEEL_RADIUS = TunerConstants.FrontLeft.WheelRadius; // m

  /** From the robot's center to each wheel, in m. */
  public static final double MODULE_DISTANCE =
      Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY);

  // --- Mechanism: the numbers the model is calculated from ---
  // TODO: your motor types, and FOC or not.
  /** Kraken X60 without FOC. At 12 V: 7.157 N*m and 374.4 A at stall, 6065 RPM free. */
  public static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60(1);

  /** Kraken X44 without FOC. At 12 V: 4.113 N*m and 279.1 A at stall, 7758 RPM free. */
  public static final DCMotor STEER_MOTOR = DCMotor.getKrakenX44(1);

  // TODO: weigh your robot, with its battery and bumpers.
  /** An ESTIMATE for a bare learning chassis, not a competition robot. */
  public static final double ROBOT_MASS = 35; // kg

  // TODO: get this from CAD.
  /** How hard the robot is to spin around its center. An ESTIMATE. */
  public static final double ROBOT_INERTIA = 4.0; // kg*m^2

  /**
   * Wheels, gears and motor rotors must spin up too, which feels like this much extra robot mass. A
   * GUESS for all four modules together. Step 9 of the recipe measures it.
   */
  public static final double SPINNING_MASS = 4.5; // kg

  /** How hard one module is to turn, including its motor and gears. A GUESS. */
  public static final double STEER_INERTIA = 0.01; // kg*m^2

  // TODO: measure this on your robot and carpet, in step 5 of the recipe.
  /**
   * The drive motors' stator current limit, in amps. It should be just under the current that makes
   * the wheels slip. 120 is Tuner's starting value. It is not right for this robot.
   */
  public static final double SLIP_CURRENT = 120;

  // --- Gains: all start at zero on purpose. You find each one in the recipe. ---
  // TODO: find these for your robot with the recipe. Leave them at 0 until then.
  public static final double STEER_KV = 0.0; // volts per module rps (step 2)
  public static final double STEER_KS = 0.0; // volts to overcome friction (step 2)
  public static final double STEER_KP = 0.0; // volts per module rotation of error (step 2)
  public static final double STEER_KD = 0.0; // volts per module rps of error (step 2)

  public static final double DRIVE_KV = 0.0; // volts per motor rps (step 3)
  public static final double DRIVE_KA = 0.0; // volts per motor rps of change each second (step 4)
  public static final double DRIVE_KS = 0.0; // volts to overcome friction (step 3)
  public static final double DRIVE_KP = 0.0; // volts per motor rps of error (step 4)

  public static final double HEADING_KP = 0.0; // rad/s of turning per radian of error (step 7)
  public static final double POSITION_KP = 0.0; // m/s per meter of error (step 7)

  // --- LQR: how much error, and how much voltage, is acceptable? ---
  public static final double LQR_ANGLE_ERROR = 5 / 360.0; // module rotations
  public static final double LQR_TURN_ERROR = 1.0; // module rps
  public static final double LQR_SPEED_ERROR = 4.0; // motor rps, about 0.2 m/s
  public static final double LQR_VOLTS = 6.0; // V

  // --- Driving ---
  // TODO: raise these as your drivers get used to the robot.
  public static final double MAX_SPEED = 3.0; // m/s
  public static final double MAX_TURN_SPEED = Math.PI; // rad/s

  // --- Drive to a point ---
  // TODO: your point, in field coordinates. (0, 0) is the center of the field, and +X points toward
  // the blue alliance wall.
  public static final Pose2d POINT = new Pose2d(3.0, 1.0, Rotation2d.fromDegrees(90));

  public static final double POINT_SPEED = 2.0; // m/s
  public static final double POINT_ACCELERATION = 2.0; // m/s^2
  public static final double POINT_TURN_SPEED = Math.PI; // rad/s
  public static final double POINT_TURN_ACCELERATION = 2 * Math.PI; // rad/s^2
  public static final double POSITION_TOLERANCE = 0.03; // m
  public static final double HEADING_TOLERANCE = Math.toRadians(2);

  private SwerveConstants() {}
}
