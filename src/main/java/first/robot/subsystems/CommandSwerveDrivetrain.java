package first.robot.subsystems;

import static first.robot.constants.SwerveConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.ModuleRequest;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.generated.TunerConstants.TunerSwerveDrivetrain;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.util.MathUtil;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

/**
 * The chassis. This is the code that runs on the robot; it does not know about simulation.
 *
 * <p>CTRE's SwerveDrivetrain runs the modules and keeps track of where the robot is. This class sets
 * the gains and adds commands. It keeps the name Tuner X uses, so Tuner's TunerConstants fits.
 */
public class CommandSwerveDrivetrain extends TunerSwerveDrivetrain implements Subsystem {
  private static final String[] MODULE_NAMES = {"FL", "FR", "BL", "BR"};

  /** Puts our settings in place of Tuner's, before CTRE's code sends them to the devices. */
  private static SwerveModuleConstants<?, ?, ?>[] withOurSettings(
      SwerveModuleConstants<?, ?, ?>... modules) {
    for (var module : modules) {
      module
          .withSteerMotorGains(steerGains(STEER_KV, STEER_KS, STEER_KP, STEER_KD))
          .withDriveMotorGains(driveGains(DRIVE_KV, DRIVE_KS, DRIVE_KP))
          .withSlipCurrent(SLIP_CURRENT)
          // The rest is what works without a Phoenix Pro license.
          .withSteerMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
          .withDriveMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
          .withFeedbackSource(SteerFeedbackType.RemoteCANcoder);
    }
    return modules;
  }

  final SwerveModuleConstants<?, ?, ?>[] moduleConstants;

  // What the modules should do now. CTRE's odometry thread calls it, over 100 times a second.
  private static final SwerveRequest IDLE = new SwerveRequest.Idle();
  private volatile SwerveRequest request = IDLE;

  // Values you can change while the program runs. The tests change them too.
  final TunableDouble steerKv = Tunables.addDouble("Swerve/Steer kV", STEER_KV);
  final TunableDouble steerKs = Tunables.addDouble("Swerve/Steer kS", STEER_KS);
  final TunableDouble steerKp = Tunables.addDouble("Swerve/Steer kP", STEER_KP);
  final TunableDouble steerKd = Tunables.addDouble("Swerve/Steer kD", STEER_KD);
  final TunableDouble driveKv = Tunables.addDouble("Swerve/Drive kV", DRIVE_KV);
  final TunableDouble driveKs = Tunables.addDouble("Swerve/Drive kS", DRIVE_KS);
  final TunableDouble driveKp = Tunables.addDouble("Swerve/Drive kP", DRIVE_KP);
  final TunableDouble slipCurrent =
      Tunables.addDouble("Swerve/Slip current (A)", SLIP_CURRENT);
  final TunableDouble headingKp = Tunables.addDouble("Swerve/Heading kP", HEADING_KP);
  final TunableDouble positionKp = Tunables.addDouble("Swerve/Position kP", POSITION_KP);

  final TunableDouble testSteerVolts = Tunables.addDouble("Swerve/Test steer volts", 0.0);
  final TunableDouble testDriveVolts = Tunables.addDouble("Swerve/Test drive volts", 0.0);
  final TunableBoolean testSpin = Tunables.addBoolean("Swerve/Test spinning", false);
  final TunableDouble testSpeed = Tunables.addDouble("Swerve/Test speed (m per s)", 1.0);

  private Slot0Configs steerGains = readSteerGains();
  private Slot0Configs driveGains = readDriveGains();
  private double currentLimit = SLIP_CURRENT;

  final StepTimer step = new StepTimer();
  private final Field2d field = new Field2d();
  private Rotation2d heldHeading = null;
  private boolean forwardIsSet = false;

  public CommandSwerveDrivetrain(
      SwerveDrivetrainConstants<?> drivetrain, SwerveModuleConstants<?, ?, ?>... modules) {
    super(drivetrain, withOurSettings(modules));
    moduleConstants = modules;
    register();
    setControl((parameters, all) -> request.apply(parameters, all));

    // For step 8 of the recipe.
    var model = new SwerveModel();
    var steer = model.lqrSteer(0.010);
    System.out.printf("LQR suggests: steer kP = %.0f, kD = %.2f%n", steer.kP(), steer.kD());
    System.out.printf("LQR suggests: drive kP = %.2f%n", model.lqrDrive(0.005));
  }

  // --- Commands ---

  /**
   * Drives from the sticks. Each input is -1 to 1. Forward is away from the driver, whichever way the
   * robot is facing. While the turn stick is centered, the robot holds its heading.
   */
  public Command drive(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier turn) {
    return run(() -> {
          var direction =
              new Translation2d(
                      MathUtil.applyDeadband(forward.getAsDouble(), 0.08),
                      MathUtil.applyDeadband(left.getAsDouble(), 0.08))
                  .times(MAX_SPEED)
                  .rotateBy(getOperatorForwardDirection());
          double turnSpeed = MathUtil.applyDeadband(turn.getAsDouble(), 0.08) * MAX_TURN_SPEED;
          if (turnSpeed != 0.0) {
            heldHeading = null;
          } else {
            turnSpeed = holdHeading();
          }
          driveField(direction, turnSpeed);
        })
        .beforeStarting(() -> heldHeading = null)
        .withName("Drive");
  }

  /** Points all the wheels one way, without driving. */
  public Command pointWheels(Rotation2d angle) {
    return run(() -> sendVolts(0.0, false, angle)).withName("Point wheels");
  }

  /** Drives straight ahead at the "Test speed" value. The robot must have room! */
  public Command driveAtTestSpeed() {
    return run(() ->
            driveRobot(
                new ChassisVelocities(Math.clamp(testSpeed.get(), -MAX_SPEED, MAX_SPEED), 0, 0)))
        .withName("Drive at test speed");
  }

  /** Turns the wheels into an X, so the robot is hard to push. */
  public Command lockWheels() {
    var brake = new SwerveRequest.SwerveDriveBrake();
    return run(() -> request = brake).withName("Lock wheels");
  }

  /** Makes the way the robot is facing "forward" for the driver. */
  public Command resetForward() {
    return runOnce(this::seedFieldCentric).withName("Reset forward");
  }

  /**
   * Applies the test voltages, with no feedforward and no feedback on the motor being tested. While
   * testing the drive motors, steering feedback holds the wheels forward, or in a circle if "Test
   * spinning" is on.
   */
  public Command applyTestVolts() {
    return run(() -> {
          double steer = Math.clamp(testSteerVolts.get(), -4.0, 4.0);
          double drive = Math.clamp(testDriveVolts.get(), -4.0, 4.0);
          if (steer != 0.0) {
            request = steerVoltsRequest(steer);
          } else {
            sendVolts(drive, testSpin.get(), Rotation2d.ZERO);
          }
        })
        .finallyDo(this::stop)
        .withName("Swerve test volts");
  }

  /** Drives in a straight line to a point, turning on the way. It does NOT avoid obstacles. */
  public Command driveTo(Pose2d goal) {
    return new DriveToPoint(this, goal);
  }

  // --- What the commands are built from ---

  /** Drives relative to the field: +X points toward the blue alliance wall. */
  void driveField(Translation2d velocity, double turnSpeed) {
    var heading = getPose().getRotation();
    driveRobot(
        new ChassisVelocities(velocity.getX(), velocity.getY(), turnSpeed)
            .toRobotRelative(heading));
  }

  /** Drives relative to the robot: +X is forward. */
  void driveRobot(ChassisVelocities velocity) {
    // The robot turns while it moves, so aim at where it will be one loop later.
    var goal = velocity.discretize(0.02);
    request =
        (parameters, modules) -> {
          // Kinematics: what must each wheel do, for the chassis to move like this?
          var wheels =
              SwerveDriveKinematics.desaturateWheelVelocities(
                  parameters.kinematics.toSwerveModuleVelocities(goal), parameters.kMaxSpeedMps);
          for (int i = 0; i < modules.length; i++) {
            modules[i].apply(
                new ModuleRequest()
                    .withVelocity(wheels[i])
                    .withDriveRequest(DriveRequestType.Velocity)
                    .withSteerRequest(SteerRequestType.Position)
                    .withUpdatePeriod(parameters.updatePeriod)
                    .withEnableFOC(false));
          }
          return StatusCode.OK;
        };
  }

  private void sendVolts(double driveVolts, boolean spin, Rotation2d angle) {
    step.start(driveVolts);
    request =
        (parameters, modules) -> {
          for (int i = 0; i < modules.length; i++) {
            // To spin, each wheel points a quarter turn away from the line to the robot's center.
            var location = parameters.moduleLocations[i];
            var direction =
                spin
                    ? new Rotation2d(location.getX(), location.getY()).plus(Rotation2d.CCW_90DEG)
                    : angle;
            modules[i].apply(
                new VoltageOut(driveVolts).withEnableFOC(false),
                new PositionVoltage(direction.getRotations()).withEnableFOC(false));
          }
          return StatusCode.OK;
        };
  }

  private static SwerveRequest steerVoltsRequest(double volts) {
    return (parameters, modules) -> {
      for (var module : modules) {
        module.apply(
            new VoltageOut(0).withEnableFOC(false), new VoltageOut(volts).withEnableFOC(false));
      }
      return StatusCode.OK;
    };
  }

  /** Forgets the last request, so nothing carries on when the robot is enabled again. */
  public void stop() {
    heldHeading = null;
    step.start(0.0);
    request = IDLE;
  }

  /** The turning speed that brings the robot back to the heading it had when it stopped turning. */
  private double holdHeading() {
    if (heldHeading == null) {
      // Let it finish turning first, or it would swing back.
      if (Math.abs(getStateCopy().Velocity.omega) > 0.2) {
        return 0.0;
      }
      heldHeading = getPose().getRotation();
    }
    return turnToward(heldHeading);
  }

  double turnToward(Rotation2d goal) {
    double error = goal.minus(getPose().getRotation()).getRadians();
    return Math.clamp(headingKp.get() * error, -MAX_TURN_SPEED, MAX_TURN_SPEED);
  }

  Translation2d moveToward(Translation2d goal) {
    return goal.minus(getPose().getTranslation()).times(positionKp.get());
  }

  /** Where the robot thinks it is: meters from the center of the field. */
  public Pose2d getPose() {
    return getStateCopy().Pose;
  }

  Field2d getField() {
    return field;
  }

  // --- Measuring ---

  /** {@code Robot} calls this every 5 ms, which is faster than the robot loop. */
  public void measure() {
    step.measure();
  }

  /**
   * Measures a step in test drive volts, so you can calculate kA. It averages from 20 to 120 ms after
   * the step, on the front left motor.
   */
  class StepTimer {
    private final StatusSignal<?> speed = getModule(0).getDriveMotor().getVelocity(false);
    private final StatusSignal<?> volts = getModule(0).getDriveMotor().getMotorVoltage(false);
    private double request = 0.0;
    private boolean running = false;
    private double startTime;
    private double firstTime;
    private double firstSpeed;
    private double speedSum;
    private double voltsSum;
    private int count;

    // The results: averages, and how fast the speed rose
    double averageVolts;
    double averageSpeed;
    double acceleration;

    StepTimer() {
      BaseStatusSignal.setUpdateFrequencyForAll(200, volts);
    }

    void start(double newRequest) {
      if (newRequest != request) {
        // Only a step from rest is useful.
        running = request == 0.0 && Math.abs(speed.getValueAsDouble()) < 0.5;
        startTime = now();
        count = 0;
        speedSum = 0;
        voltsSum = 0;
      }
      request = newRequest;
    }

    void measure() {
      BaseStatusSignal.refreshAll(speed, volts);
      if (!running || now() < startTime + 0.02) {
        return;
      }
      double value = speed.getValueAsDouble();
      double time = speed.getTimestamp().getTime();
      if (count == 0) {
        firstTime = time;
        firstSpeed = value;
      }
      speedSum += value;
      voltsSum += volts.getValueAsDouble();
      count++;
      if (now() >= startTime + 0.12 && time > firstTime) {
        running = false;
        averageVolts = voltsSum / count;
        averageSpeed = speedSum / count;
        acceleration = (value - firstSpeed) / (time - firstTime);
      }
    }

    private static double now() {
      return System.nanoTime() / 1e9;
    }
  }

  /** Applies changed gains and publishes the plots. */
  @Override
  public void periodic() {
    applyChanges();

    // "Forward" for the driver depends on the alliance. After it is set once, change it only while
    // disabled, so the controls never flip during a match.
    if (!forwardIsSet || RobotState.isDisabled()) {
      MatchState.getAlliance()
          .ifPresent(
              alliance -> {
                setOperatorForwardDirection(alliance);
                forwardIsSet = true;
              });
    }

    var pose = getPose();
    field.setRobotPose(pose);
    Telemetry.log("Field", field);
    Telemetry.log("Swerve/X (m)", pose.getX());
    Telemetry.log("Swerve/Y (m)", pose.getY());
    Telemetry.log("Swerve/Heading (deg)", pose.getRotation().getDegrees());

    Telemetry.log("Swerve/Step/Volts", step.averageVolts);
    Telemetry.log("Swerve/Step/Speed (motor rps)", step.averageSpeed);
    Telemetry.log("Swerve/Step/Acceleration (motor rps per s)", step.acceleration);

    for (int i = 0; i < MODULE_NAMES.length; i++) {
      String name = "Swerve/" + MODULE_NAMES[i] + "/";
      var steer = getModule(i).getSteerMotor();
      var drive = getModule(i).getDriveMotor();
      double angle = steer.getPosition().getValueAsDouble();
      double error = steer.getClosedLoopError().getValueAsDouble();
      Telemetry.log(name + "Steer angle (deg)", wrapped(angle));
      Telemetry.log(name + "Steer goal (deg)", wrapped(angle + error));
      Telemetry.log(name + "Steer speed (rps)", steer.getVelocity().getValueAsDouble());
      Telemetry.log(name + "Steer volts", steer.getMotorVoltage().getValueAsDouble());
      Telemetry.log(name + "Drive speed (motor rps)", drive.getVelocity().getValueAsDouble());
      Telemetry.log(
          name + "Drive goal (motor rps)", drive.getClosedLoopReference().getValueAsDouble());
      Telemetry.log(name + "Drive volts", drive.getMotorVoltage().getValueAsDouble());
      Telemetry.log(name + "Drive current (A)", drive.getStatorCurrent().getValueAsDouble());
    }
  }

  private static double wrapped(double rotations) {
    return MathUtil.inputModulus(rotations * 360, -180, 180);
  }

  private void applyChanges() {
    var newSteer = readSteerGains();
    if (!newSteer.serialize().equals(steerGains.serialize())) {
      for (var module : getModules()) {
        module.getSteerMotor().getConfigurator().apply(newSteer);
      }
      steerGains = newSteer;
    }
    var newDrive = readDriveGains();
    if (!newDrive.serialize().equals(driveGains.serialize())) {
      for (var module : getModules()) {
        module.getDriveMotor().getConfigurator().apply(newDrive);
      }
      driveGains = newDrive;
    }
    double newLimit = Math.clamp(slipCurrent.get(), 5.0, 120.0);
    if (newLimit != currentLimit) {
      for (var module : getModules()) {
        // Read the limits first, to keep the supply limit as it is.
        var limits = new CurrentLimitsConfigs();
        module.getDriveMotor().getConfigurator().refresh(limits);
        module
            .getDriveMotor()
            .getConfigurator()
            .apply(limits.withStatorCurrentLimit(newLimit).withStatorCurrentLimitEnable(true));
      }
      currentLimit = newLimit;
    }
  }

  private Slot0Configs readSteerGains() {
    return steerGains(steerKv.get(), steerKs.get(), steerKp.get(), steerKd.get());
  }

  private Slot0Configs readDriveGains() {
    return driveGains(driveKv.get(), driveKs.get(), driveKp.get());
  }

  private static Slot0Configs steerGains(double v, double s, double p, double d) {
    return new Slot0Configs()
        .withKV(v)
        .withKS(s)
        .withKP(p)
        .withKD(d)
        // The goal usually stands still, so let kS push toward it.
        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
  }

  private static Slot0Configs driveGains(double v, double s, double p) {
    return new Slot0Configs().withKV(v).withKS(s).withKP(p);
  }
}
