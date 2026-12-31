package first.robot.subsystems;

import static first.robot.constants.SwerveConstants.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/** Checks the calculated numbers against WPILib's motor physics. No motor controller involved. */
class SwerveModelTest {
  private final SwerveModel model = new SwerveModel();

  @BeforeAll
  static void startHal() {
    HAL.initialize();
  }

  /** Speed in rps after holding a voltage for some seconds, starting from rest. */
  private static double speed(
      DCMotor motor, double inertia, double gearing, double volts, double seconds) {
    var sim =
        new DCMotorSim(
            Models.angularPositionFromPhysicalConstants(motor, inertia, gearing), motor);
    sim.setInputVoltage(volts);
    sim.update(seconds);
    return sim.getAngularVelocity() / (2 * Math.PI);
  }

  @Test
  void steeringMatchesWpilib() {
    assertEquals(
        1.0, speed(STEER_MOTOR, STEER_INERTIA, STEER_GEARING, model.steerKv, 1.0), 0.01);
    double timeConstant = model.steerKa / model.steerKv;
    assertEquals(
        1 - Math.exp(-1),
        speed(STEER_MOTOR, STEER_INERTIA, STEER_GEARING, model.steerKv, timeConstant),
        0.01);
  }

  @Test
  void drivingMatchesWpilib() {
    // One motor, pushing a quarter of the robot
    double radius = WHEEL_RADIUS / DRIVE_GEARING;
    double inertia = (ROBOT_MASS + SPINNING_MASS) / 4 * radius * radius;
    assertEquals(50.0, speed(DRIVE_MOTOR, inertia, 1, model.driveKv * 50, 2.0), 0.1);
    double timeConstant = model.driveKa / model.driveKv;
    assertEquals(
        50 * (1 - Math.exp(-1)),
        speed(DRIVE_MOTOR, inertia, 1, model.driveKv * 50, timeConstant),
        0.2);
  }

  @Test
  void spinningIsEasierThanDriving() {
    // True for this robot. A robot with its mass far from the center could be the other way round.
    assertTrue(model.blocksKa < model.spinKa);
    assertTrue(model.spinKa < model.driveKa);
  }
}
