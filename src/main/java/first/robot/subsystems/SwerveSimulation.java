package first.robot.subsystems;

import static first.robot.constants.SwerveConstants.*;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.BatterySim;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

/**
 * Pretends to be the real chassis. Only created in simulation.
 *
 * <p>Each step: read every Talon's voltage, work out how the wheels and the robot move, then tell the
 * Talons, CANcoders and gyro what they would have seen. CTRE has a simulation too, but in it the robot
 * has no mass and the wheels never slip, and those are two things this recipe is about.
 */
public class SwerveSimulation {
  /** Faster than the robot loop, because the real Talon also reacts faster than the robot loop. */
  public static final double PERIOD = 0.005; // s

  /** The physics takes smaller steps than that, because a slipping wheel changes speed quickly. */
  private static final int STEPS = 25;

  private static final double DT = PERIOD / STEPS;

  /** Sliding speed at which a tire gives about 3/4 of its grip, in m/s. A guess. */
  private static final double SLIP_SPEED = 0.03;

  /** Another robot catches a corner: enough to skid ours around. */
  private static final double SHOVE_TORQUE = 300; // N*m

  private static final double SHOVE_TIME = 0.1; // s

  // Things to try. The robot code does not know about any of them.
  final TunableBoolean onBlocks = Tunables.addBoolean("Swerve/Sim/On blocks", false);
  final TunableBoolean againstWall = Tunables.addBoolean("Swerve/Sim/Against a wall", false);
  final TunableDouble grip = Tunables.addDouble("Swerve/Sim/Grip", 1.1);
  final TunableDouble extraMass = Tunables.addDouble("Swerve/Sim/Extra mass (kg)", 0.0);
  final TunableDouble wheelRadius =
      Tunables.addDouble("Swerve/Sim/True wheel radius (in)", WHEEL_RADIUS / 0.0254);

  /** Friction, as the voltage needed to overcome it. */
  final TunableDouble steerFriction =
      Tunables.addDouble("Swerve/Sim/Steer friction (V)", 0.0);

  final TunableDouble driveFriction =
      Tunables.addDouble("Swerve/Sim/Drive friction (V)", 0.0);

  private final CommandSwerveDrivetrain drivetrain;
  private final Module[] modules = new Module[4];

  // The robot's true position and speed on the field. Odometry can only estimate these.
  private double x;
  private double y;
  private double heading;
  private double gyroHeading; // the gyro keeps counting when the robot is put back
  private double vx;
  private double vy;
  private double turnSpeed;

  private double battery = 12.0;
  private double shoveTimeLeft = 0.0;
  private double slip;

  public SwerveSimulation(CommandSwerveDrivetrain drivetrain) {
    this.drivetrain = drivetrain;
    for (int i = 0; i < modules.length; i++) {
      modules[i] = new Module(drivetrain.getModule(i), drivetrain.moduleConstants[i]);
    }
  }

  /** Advances the physics by {@link #PERIOD}. */
  public void update() {
    for (var module : modules) {
      module.readVolts();
    }
    slip = 0;
    for (int i = 0; i < STEPS; i++) {
      moveRobot();
    }
    double amps = 0;
    for (var module : modules) {
      module.writeSensors();
      amps += module.drive.getSupplyCurrent() + module.steer.getSupplyCurrent();
    }
    // The voltage sags under load. It moves gradually, because the Talon's current is an average.
    battery += 0.1 * (BatterySim.calculateDefaultBatteryLoadedVoltage(amps) - battery);

    var gyro = drivetrain.getPigeon().getSimState();
    gyro.setSupplyVoltage(battery);
    gyro.setRawYaw(Math.toDegrees(gyroHeading));
    gyro.setAngularVelocityZProj(Math.toDegrees(turnSpeed));
    publish();
  }

  private void moveRobot() {
    double mass = ROBOT_MASS + extraMass.get();
    double inertia = ROBOT_INERTIA * mass / ROBOT_MASS;
    double mostForce = onBlocks.get() ? 0 : grip.get() * mass * 9.81 / 4; // for each wheel

    double forceX = 0;
    double forceY = 0;
    double torque = 0;
    for (var module : modules) {
      module.update(mostForce);
      forceX += module.forceX;
      forceY += module.forceY;
      torque += module.armX * module.forceY - module.armY * module.forceX;
      if (mostForce > 0) {
        slip = Math.max(slip, module.slip);
      }
    }
    if (onBlocks.get() || againstWall.get()) {
      vx = 0;
      vy = 0;
      turnSpeed = 0;
      return;
    }
    if (shoveTimeLeft > 0) {
      torque += SHOVE_TORQUE;
      shoveTimeLeft -= DT;
    }
    // Newton's second law, for moving and for turning
    vx += forceX / mass * DT;
    vy += forceY / mass * DT;
    turnSpeed += torque / inertia * DT;
    x += vx * DT;
    y += vy * DT;
    heading += turnSpeed * DT;
    gyroHeading += turnSpeed * DT;
  }

  /** Where the robot really is. */
  public Pose2d getTruePose() {
    return new Pose2d(x, y, Rotation2d.fromRadians(heading));
  }

  public double getBattery() {
    return battery;
  }

  /** Stops the robot and puts it back at (0, 0), and tells the robot code. */
  public void putBack() {
    x = 0;
    y = 0;
    heading = 0;
    vx = 0;
    vy = 0;
    turnSpeed = 0;
    drivetrain.resetPose(Pose2d.ZERO);
  }

  /** Knocks the robot off its heading. */
  public void shove() {
    shoveTimeLeft = SHOVE_TIME;
  }

  private void publish() {
    var pose = getTruePose();
    drivetrain.getField().getObject("True position").setPose(pose);
    Telemetry.log("Swerve/Sim/True X (m)", x);
    Telemetry.log("Swerve/Sim/True Y (m)", y);
    Telemetry.log("Swerve/Sim/True heading (deg)", pose.getRotation().getDegrees());
    Telemetry.log(
        "Swerve/Sim/Odometry error (m)",
        drivetrain.getPose().getTranslation().getDistance(pose.getTranslation()));
    Telemetry.log("Swerve/Sim/Wheel slip (m per s)", slip);
    Telemetry.log("Swerve/Sim/Battery (V)", battery);
  }

  /** One module: a motor that turns the wheel, a motor that points it, and a tire. */
  private class Module {
    // The wheel, its gears and its motor's rotor, at the wheel
    private static final double WHEEL_INERTIA = SPINNING_MASS / 4 * WHEEL_RADIUS * WHEEL_RADIUS;

    private final TalonFXSimState drive;
    private final TalonFXSimState steer;
    private final CANcoderSimState encoder;
    private final double locationX;
    private final double locationY;
    private final double coupling;

    private double driveVolts;
    private double steerVolts;
    private double angle; // radians, 0 is forward
    private double angleSpeed;
    private double wheelTurned; // radians
    private double wheelSpeed;

    // Results of the last step: the push on the robot, and where it acts from the robot's center
    private double forceX;
    private double forceY;
    private double armX;
    private double armY;
    private double slip;

    Module(
        SwerveModule<TalonFX, TalonFX, CANcoder> module, SwerveModuleConstants<?, ?, ?> constants) {
      drive = module.getDriveMotor().getSimState();
      steer = module.getSteerMotor().getSimState();
      encoder = module.getEncoder().getSimState();
      drive.Orientation = orientation(constants.DriveMotorInverted);
      steer.Orientation = orientation(constants.SteerMotorInverted);
      encoder.Orientation = orientation(constants.EncoderInverted);
      encoder.SensorOffset = constants.EncoderOffset;
      // Without this the Talon thinks it is an X60, gets its own current wrong and runs away.
      steer.setMotorType(TalonFXSimState.MotorType.KrakenX44);

      locationX = constants.LocationX;
      locationY = constants.LocationY;
      // Turning the module also turns the drive motor a little.
      coupling = constants.CouplingGearRatio * (constants.DriveMotorInverted ? -1 : 1);
    }

    private static ChassisReference orientation(boolean inverted) {
      return inverted
          ? ChassisReference.Clockwise_Positive
          : ChassisReference.CounterClockwise_Positive;
    }

    void readVolts() {
      drive.setSupplyVoltage(battery);
      steer.setSupplyVoltage(battery);
      encoder.setSupplyVoltage(battery);
      driveVolts = drive.getMotorVoltage();
      steerVolts = steer.getMotorVoltage();
    }

    void update(double mostForce) {
      // Steering: torque from the motor, then friction
      double steerTorque =
          STEER_MOTOR.getTorque(
                  STEER_MOTOR.getCurrent(angleSpeed * STEER_GEARING, steerVolts))
              * STEER_GEARING;
      angleSpeed += steerTorque / STEER_INERTIA * DT;
      angleSpeed =
          slowed(
              angleSpeed,
              frictionTorque(steerFriction.get(), STEER_MOTOR.Kt / STEER_MOTOR.R, STEER_GEARING)
                  / STEER_INERTIA);
      angle += angleSpeed * DT;

      // How fast is the tire sliding over the carpet, along the wheel and across it?
      double cos = Math.cos(heading);
      double sin = Math.sin(heading);
      armX = locationX * cos - locationY * sin;
      armY = locationX * sin + locationY * cos;
      double groundX = vx - turnSpeed * armY;
      double groundY = vy + turnSpeed * armX;
      double wheelX = Math.cos(heading + angle);
      double wheelY = Math.sin(heading + angle);
      double radius = wheelRadius.get() * 0.0254;
      double along = wheelSpeed * radius - (groundX * wheelX + groundY * wheelY);
      double across = groundX * wheelY - groundY * wheelX;
      slip = Math.hypot(along, across);

      // The tire pushes against the slide, up to its grip.
      double push = slip > 0 ? mostForce * Math.tanh(slip / SLIP_SPEED) / slip : 0;
      double forceAlong = push * along;
      double forceAcross = push * across;
      forceX = forceAlong * wheelX - forceAcross * wheelY;
      forceY = forceAlong * wheelY + forceAcross * wheelX;

      // Driving: the motor turns the wheel, and the carpet pushes back
      double motorSpeed = wheelSpeed * DRIVE_GEARING + angleSpeed * coupling;
      double driveTorque =
          DRIVE_MOTOR.getTorque(DRIVE_MOTOR.getCurrent(motorSpeed, driveVolts)) * DRIVE_GEARING;
      wheelSpeed += (driveTorque - forceAlong * radius) / WHEEL_INERTIA * DT;
      wheelSpeed =
          slowed(
              wheelSpeed,
              frictionTorque(driveFriction.get(), DRIVE_MOTOR.Kt / DRIVE_MOTOR.R, DRIVE_GEARING)
                  / WHEEL_INERTIA);
      wheelTurned += wheelSpeed * DT;
    }

    private static double frictionTorque(double volts, double torquePerVolt, double gearing) {
      return Math.max(0, volts) * torquePerVolt * gearing;
    }

    /** Friction slows things down, and can hold them still, but never pushes them backward. */
    private static double slowed(double speed, double deceleration) {
      return Math.copySign(Math.max(0, Math.abs(speed) - deceleration * DT), speed);
    }

    void writeSensors() {
      double motorTurned = wheelTurned * DRIVE_GEARING + angle * coupling;
      double motorSpeed = wheelSpeed * DRIVE_GEARING + angleSpeed * coupling;
      drive.setRawRotorPosition(motorTurned / (2 * Math.PI));
      drive.setRotorVelocity(motorSpeed / (2 * Math.PI));
      steer.setRawRotorPosition(angle * STEER_GEARING / (2 * Math.PI));
      steer.setRotorVelocity(angleSpeed * STEER_GEARING / (2 * Math.PI));
      encoder.setRawPosition(angle / (2 * Math.PI));
      encoder.setVelocity(angleSpeed / (2 * Math.PI));
    }
  }
}
