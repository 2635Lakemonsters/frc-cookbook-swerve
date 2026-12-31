package first.robot.subsystems;

import static first.robot.constants.SwerveConstants.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Checks the robot code and the simulated devices together. Takes a while: it is real time. */
class SwerveTest {
  private final SwerveBench bench = SwerveBench.fresh();
  private final CommandSwerveDrivetrain drivetrain = bench.drivetrain;
  private final SwerveSimulation simulation = bench.simulation;
  private final SwerveModel model = new SwerveModel();

  private void driveFor(double forward, double left, double turn, double seconds) {
    var velocity = new ChassisVelocities(forward, left, turn);
    bench.run(Commands.run(() -> drivetrain.driveRobot(velocity)), seconds);
  }

  @Test
  void allModulesSteerToAnAngle() {
    bench.run(drivetrain.pointWheels(Rotation2d.fromDegrees(60)), 0.6);
    for (var module : drivetrain.getModules()) {
      var angle = Rotation2d.fromRotations(module.getEncoder().getPosition().getValueAsDouble());
      assertEquals(0, angle.minus(Rotation2d.fromDegrees(60)).getDegrees(), 2);
    }
  }

  @Test
  void drivesForward() {
    driveFor(1, 0, 0, 1);
    assertTrue(simulation.getTruePose().getX() > 0.8);
    assertEquals(0, simulation.getTruePose().getY(), 0.05);
  }

  @Test
  void drivesLeft() {
    driveFor(0, 1, 0, 1);
    assertTrue(simulation.getTruePose().getY() > 0.7);
    assertEquals(0, simulation.getTruePose().getX(), 0.1);
  }

  @Test
  void spinsCounterclockwise() {
    driveFor(0, 0, 1, 1);
    assertTrue(simulation.getTruePose().getRotation().getDegrees() > 40);
  }

  @Test
  void forwardIsAwayFromTheDriver() {
    // Red drivers look toward the blue wall, which is +X. Blue drivers look the other way.
    bench.run(drivetrain.drive(() -> 0.4, () -> 0, () -> 0), 1);
    double red = simulation.getTruePose().getX();
    assertTrue(red > 0.5);

    bench.setAlliance(AllianceStationID.BLUE_1);
    bench.run(drivetrain.drive(() -> 0.4, () -> 0, () -> 0), 1);
    assertTrue(simulation.getTruePose().getX() < red - 0.5);
  }

  @Test
  void odometryIsRightUnlessTheWheelsSlip() {
    driveFor(1, 0, 1, 1.5);
    assertEquals(0, odometryError(), 0.05);

    // Stop first, because changing a current limit holds up the robot code for a moment.
    bench.run(drivetrain.pointWheels(Rotation2d.ZERO), 0.4);
    simulation.grip.set(0.8); // worn tread
    drivetrain.slipCurrent.set(120);
    bench.run(drivetrain.pointWheels(Rotation2d.ZERO), 0.4);
    driveFor(3, 0, 0, 1);
    assertTrue(odometryError() > 0.1);
  }

  private double odometryError() {
    return drivetrain
        .getPose()
        .getTranslation()
        .getDistance(simulation.getTruePose().getTranslation());
  }

  @Test
  void aStepInVoltsMeasuresKa() {
    drivetrain.testDriveVolts.set(1.0);
    bench.run(drivetrain.applyTestVolts(), 0.3);
    var step = drivetrain.step;
    double kA = (step.averageVolts - model.driveKv * step.averageSpeed) / step.acceleration;
    assertEquals(model.driveKa, kA, 0.12 * model.driveKa);
  }

  @Test
  void wheelsSlipAtTheCalculatedCurrent() {
    drivetrain.slipCurrent.set(120);
    simulation.againstWall.set(true);
    drivetrain.testDriveVolts.set(2.0);
    bench.run(drivetrain.applyTestVolts(), 0.6);
    var current = drivetrain.getModule(0).getDriveMotor().getStatorCurrent();
    assertEquals(SwerveModel.slipCurrent(1.1), current.getValueAsDouble(), 2);
  }

  @Test
  void holdsItsHeadingAfterAShove() {
    int[] loops = {0};
    double[] furthest = {0};
    bench.every20ms =
        () -> {
          if (loops[0]++ == 20) {
            simulation.shove();
          }
          furthest[0] = Math.max(furthest[0], Math.abs(trueHeading()));
        };
    bench.run(drivetrain.drive(() -> 0.3, () -> 0, () -> 0), 2.0);
    assertTrue(furthest[0] > 15, "The shove did nothing");
    assertEquals(0, trueHeading(), 2);
  }

  private double trueHeading() {
    return simulation.getTruePose().getRotation().getDegrees();
  }

  @Test
  void drivesToAPoint() {
    double time = bench.run(drivetrain.driveTo(POINT), 5);
    assertTrue(time < 4, "It didn't get there");
    var error = POINT.minus(simulation.getTruePose());
    assertEquals(0, error.getTranslation().getNorm(), 0.1);
    assertEquals(0, error.getRotation().getDegrees(), 4);
  }
}
