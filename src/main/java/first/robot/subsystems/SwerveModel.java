package first.robot.subsystems;

import static first.robot.constants.SwerveConstants.*;

import org.wpilib.math.controller.LinearQuadraticRegulator;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;

/**
 * Predicts how the modules behave, using only the motors, gearing, mass and inertia.
 *
 * <p>Steering and driving use the same model, with different numbers: {@code volts = kV * velocity +
 * kA * acceleration}
 *
 * <p>Spoiler: this does the calculations from the recipe. Try them yourself first. The tests use this
 * class to check your answers.
 */
public class SwerveModel {
  private static final double GRAVITY = 9.81; // m/s^2

  /** Steering, in module rotations. */
  public final double steerKv = STEER_GEARING * 2 * Math.PI / STEER_MOTOR.Kv;

  public final double steerKa =
      STEER_INERTIA * 2 * Math.PI / (STEER_GEARING * torquePerVolt(STEER_MOTOR));

  /** Driving, in motor rotations. */
  public final double driveKv = 2 * Math.PI / DRIVE_MOTOR.Kv;

  /** With the wheels on the floor, driving straight. */
  public final double driveKa;

  /** With the wheels on the floor, spinning in place. */
  public final double spinKa;

  /** With the wheels off the floor. */
  public final double blocksKa;

  public SwerveModel() {
    driveKa = kaForMass(ROBOT_MASS + SPINNING_MASS);
    // Spinning, the wheels only feel the robot's inertia, from as far out as they are mounted.
    spinKa = kaForMass(ROBOT_INERTIA / (MODULE_DISTANCE * MODULE_DISTANCE) + SPINNING_MASS);
    blocksKa = kaForMass(SPINNING_MASS);
  }

  private static double torquePerVolt(DCMotor motor) {
    // R = 12 V / stall current, Kt = stall torque / stall current. WPILib has worked these out.
    return motor.Kt / motor.R;
  }

  /** kA for one drive motor, when the four of them share this mass. */
  private static double kaForMass(double mass) {
    double distancePerRadian = WHEEL_RADIUS / DRIVE_GEARING; // of the motor
    double inertiaAtMotor = mass / 4 * distancePerRadian * distancePerRadian;
    return inertiaAtMotor * 2 * Math.PI / torquePerVolt(DRIVE_MOTOR);
  }

  /** The stator current at which the wheels start to slip, for a given grip. */
  public static double slipCurrent(double grip) {
    double forcePerWheel = grip * ROBOT_MASS * GRAVITY / 4;
    double torqueAtMotor = forcePerWheel * WHEEL_RADIUS / DRIVE_GEARING;
    return torqueAtMotor / DRIVE_MOTOR.Kt;
  }

  /** Feedback gains: volts = kP * (angle error) + kD * (velocity error). */
  public record FeedbackGains(double kP, double kD) {}

  /** Lets LQR choose the steering gains. loopSeconds is how old a CANcoder reading can be. */
  public FeedbackGains lqrSteer(double loopSeconds) {
    var lqr =
        new LinearQuadraticRegulator<N2, N1, N2>(
            Models.linearPositionFromSysId(steerKv, steerKa),
            VecBuilder.fill(LQR_ANGLE_ERROR, LQR_TURN_ERROR),
            VecBuilder.fill(LQR_VOLTS),
            loopSeconds);
    return new FeedbackGains(lqr.getK().get(0, 0), lqr.getK().get(0, 1));
  }

  /** Lets LQR choose the drive kP. loopSeconds is how old a speed reading can be. */
  public double lqrDrive(double loopSeconds) {
    var lqr =
        new LinearQuadraticRegulator<N1, N1, N1>(
            Models.angularVelocityFromSysId(driveKv, driveKa),
            VecBuilder.fill(LQR_SPEED_ERROR),
            VecBuilder.fill(LQR_VOLTS),
            loopSeconds);
    return lqr.getK().get(0, 0);
  }
}
