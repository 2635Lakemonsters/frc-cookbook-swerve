package first.robot.generated;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants.PigeonArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import first.robot.subsystems.CommandSwerveDrivetrain;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

/**
 * What the hardware is: IDs, offsets, gear ratios and module positions.
 *
 * <p>TODO: replace this whole file with the one Tuner X generates for your robot ("Generate only
 * TunerConstants"). It is laid out like Tuner's, so the rest of the code doesn't change. If Tuner's
 * version has a different first line, copy the "package" line from this one.
 *
 * <p>This version was written by hand so the simulation works before the robot exists. The IDs and
 * offsets are placeholders. Gains don't belong here: they are in SwerveConstants, and the drivetrain
 * ignores any that Tuner writes.
 */
public class TunerConstants {
  public static final CANBus kCANBus = new CANBus(CANPort.CAN_S0);
  private static final int kPigeonId = 20;

  // SDS MK5n with the 14-tooth pinion (R2)
  private static final double kDriveGearRatio = (54.0 / 14.0) * (25.0 / 32.0) * (30.0 / 15.0);
  private static final double kSteerGearRatio = 287.0 / 11.0;

  /** Drive motor turns caused by turning the module once. An estimate: Tuner measures it. */
  private static final double kCoupleRatio = 54.0 / 14.0;

  private static final Distance kWheelRadius = Inches.of(2.0);

  /** Speed at 12 V: the motor's free speed, through the gears and the wheel. */
  public static final LinearVelocity kSpeedAt12Volts = MetersPerSecond.of(5.35);

  private static final TalonFXConfiguration driveInitialConfigs =
      new TalonFXConfiguration()
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  .withSupplyCurrentLimit(Amps.of(60))
                  .withSupplyCurrentLimitEnable(true));
  private static final TalonFXConfiguration steerInitialConfigs =
      new TalonFXConfiguration()
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  .withStatorCurrentLimit(Amps.of(60))
                  .withStatorCurrentLimitEnable(true));

  public static final SwerveDrivetrainConstants<?> DrivetrainConstants =
      new SwerveDrivetrainConstants<>()
          .withNetwork(kCANBus)
          .withPigeonType(PigeonArrangement.Pigeon2)
          .withPigeonId(kPigeonId);

  private static final SwerveModuleConstantsFactory<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      ConstantCreator =
          new SwerveModuleConstantsFactory<
                  TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
              .withDriveMotorGearRatio(kDriveGearRatio)
              .withSteerMotorGearRatio(kSteerGearRatio)
              .withCouplingGearRatio(kCoupleRatio)
              .withWheelRadius(kWheelRadius)
              .withSpeedAt12Volts(kSpeedAt12Volts)
              .withDriveMotorType(DriveMotorArrangement.TalonFX_Integrated_KrakenX60)
              .withSteerMotorType(SteerMotorArrangement.TalonFX_Integrated_KrakenX44)
              .withDriveMotorInitialConfigs(driveInitialConfigs)
              .withSteerMotorInitialConfigs(steerInitialConfigs)
              .withEncoderInitialConfigs(new CANcoderConfiguration());

  // Steer ID, drive ID, encoder ID, encoder offset, x (forward), y (left), drive inverted
  public static final SwerveModuleConstants<?, ?, ?> FrontLeft =
      module(5, 1, 11, Rotations.of(0), Inches.of(10.5), Inches.of(10.5), false);
  public static final SwerveModuleConstants<?, ?, ?> FrontRight =
      module(6, 2, 12, Rotations.of(0), Inches.of(10.5), Inches.of(-10.5), true);
  public static final SwerveModuleConstants<?, ?, ?> BackLeft =
      module(7, 3, 13, Rotations.of(0), Inches.of(-10.5), Inches.of(10.5), false);
  public static final SwerveModuleConstants<?, ?, ?> BackRight =
      module(8, 4, 14, Rotations.of(0), Inches.of(-10.5), Inches.of(-10.5), true);

  private static SwerveModuleConstants<?, ?, ?> module(
      int steerId, int driveId, int encoderId, Angle offset, Distance x, Distance y,
      boolean driveInverted) {
    return ConstantCreator.createModuleConstants(
        steerId, driveId, encoderId, offset, x, y, driveInverted, false, false);
  }

  /** Call this only once. */
  public static CommandSwerveDrivetrain createDrivetrain() {
    return new CommandSwerveDrivetrain(
        DrivetrainConstants, FrontLeft, FrontRight, BackLeft, BackRight);
  }

  /** CTRE's swerve drivetrain, for this robot's kinds of motors and sensors. */
  public static class TunerSwerveDrivetrain
      extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder, Pigeon2> {
    public TunerSwerveDrivetrain(
        SwerveDrivetrainConstants<?> drivetrain, SwerveModuleConstants<?, ?, ?>... modules) {
      super(TalonFX::new, TalonFX::new, CANcoder::new, Pigeon2::new, drivetrain, modules);
    }
  }
}
