package first.robot.subsystems;

import static first.robot.constants.SwerveConstants.*;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import org.junit.jupiter.api.Test;

/**
 * Checks the gains you put in SwerveConstants. A gain that is still 0 is skipped.
 *
 * <p>If one is wrong, the message says whether it is too high or too low, but not the answer.
 */
class MyGainsTest {
  private static final double ALLOWED_ERROR = 0.10; // 10%

  private final SwerveModel model = new SwerveModel();

  @Test
  void steerKv() {
    check("STEER_KV", STEER_KV, model.steerKv);
  }

  @Test
  void driveKv() {
    check("DRIVE_KV", DRIVE_KV, model.driveKv);
  }

  @Test
  void driveKa() {
    check("DRIVE_KA", DRIVE_KA, model.driveKa);
  }

  private static void check(String name, double yours, double calculated) {
    assumeTrue(yours != 0.0, name + " is still 0, so there is nothing to check yet");
    boolean close = Math.abs(yours - calculated) <= ALLOWED_ERROR * calculated;
    assertTrue(close, name + " = " + yours + " is too " + (yours > calculated ? "high" : "low"));
  }
}
