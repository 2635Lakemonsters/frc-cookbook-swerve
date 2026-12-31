package first.robot;

import static first.robot.constants.SwerveConstants.POINT;

import first.robot.constants.DriverConstants;
import first.robot.generated.TunerConstants;
import first.robot.subsystems.CommandSwerveDrivetrain;
import first.robot.subsystems.SwerveSimulation;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandGamepad;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.geometry.Rotation2d;

public class Robot extends TimedRobot {
  private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
  private final CommandGamepad driver =
      new CommandGamepad(DriverConstants.DRIVER_CONTROLLER_PORT);

  public Robot() {
    configureBindings();
    addPeriodic(drivetrain::measure, 0.005);

    if (isSimulation()) {
      var simulation = new SwerveSimulation(drivetrain);
      addPeriodic(simulation::update, SwerveSimulation.PERIOD);
      driver.back().onTrue(Commands.runOnce(simulation::putBack)); // Keyboard 0: B
      driver.guide().onTrue(Commands.runOnce(simulation::shove)); // Keyboard 0: N
    } else {
      driver.back().onTrue(drivetrain.resetForward());
    }
  }

  private void configureBindings() {
    // Pushing a stick forward or left gives a negative value, so flip them. Keyboard 0: WASD, E, R
    drivetrain.setDefaultCommand(
        drivetrain.drive(
            () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX()));

    // Teleoperated: hold a button.
    var teleop = RobotModeTriggers.teleop();
    driver.faceDown().and(teleop).whileTrue(drivetrain.pointWheels(Rotation2d.ZERO)); // Z
    driver
        .faceRight()
        .and(teleop)
        .whileTrue(drivetrain.pointWheels(Rotation2d.fromDegrees(60))); // X
    driver.faceLeft().and(teleop).whileTrue(drivetrain.driveAtTestSpeed()); // C
    driver.faceUp().and(teleop).whileTrue(drivetrain.driveTo(POINT)); // V
    driver.rightBumper().and(teleop).whileTrue(drivetrain.lockWheels());

    // Utility: send fixed voltages, to check the model before trusting any gains.
    RobotModeTriggers.utility().whileTrue(drivetrain.applyTestVolts());

    RobotModeTriggers.disabled()
        .onTrue(Commands.runOnce(drivetrain::stop, drivetrain).ignoringDisable(true));
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }
}
