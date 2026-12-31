package first.robot.subsystems;

import com.ctre.phoenix6.unmanaged.Unmanaged;
import first.robot.generated.TunerConstants;
import org.wpilib.backend.NetworkTablesTunableBackend;
import org.wpilib.command2.Command;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.telemetry.DiscardTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.tunable.TunableRegistry;

/**
 * Runs the real drivetrain code against the simulated chassis, without the simulator window. There is
 * one for all the tests, because CTRE's code allows only one drivetrain at a time.
 */
class SwerveBench {
  private static SwerveBench bench;

  final CommandSwerveDrivetrain drivetrain;
  final SwerveSimulation simulation;

  /** The bench, with working gains and the robot at (0, 0). */
  static SwerveBench fresh() {
    if (bench == null) {
      bench = new SwerveBench();
    }
    bench.reset();
    return bench;
  }

  private SwerveBench() {
    HAL.initialize();
    TunableRegistry.registerBackend(
        "", new NetworkTablesTunableBackend(NetworkTableInstance.getDefault(), "/Tunables"));
    TelemetryRegistry.registerBackend("", new DiscardTelemetryBackend());
    drivetrain = TunerConstants.createDrivetrain();
    simulation = new SwerveSimulation(drivetrain);
  }

  private void reset() {
    every20ms = () -> {};
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    setAlliance(AllianceStationID.RED_1);
    var model = new SwerveModel();
    drivetrain.steerKv.set(model.steerKv);
    drivetrain.steerKs.set(0);
    drivetrain.steerKp.set(50);
    drivetrain.steerKd.set(0);
    drivetrain.driveKv.set(model.driveKv);
    drivetrain.driveKs.set(0);
    drivetrain.driveKp.set(0.1);
    drivetrain.slipCurrent.set(40);
    drivetrain.headingKp.set(4);
    drivetrain.positionKp.set(3);
    drivetrain.testSteerVolts.set(0);
    drivetrain.testDriveVolts.set(0);
    drivetrain.testSpin.set(false);
    simulation.onBlocks.set(false);
    simulation.againstWall.set(false);
    simulation.grip.set(1.1);
    simulation.extraMass.set(0);
    simulation.steerFriction.set(0);
    simulation.driveFriction.set(0);
    // Wheels forward and still, then back to the start
    run(drivetrain.pointWheels(Rotation2d.ZERO), 0.8);
    simulation.putBack();
    run(drivetrain.pointWheels(Rotation2d.ZERO), 0.1);
  }

  /** Changes alliance while disabled, because the drivetrain ignores a change during a match. */
  void setAlliance(AllianceStationID station) {
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAllianceStationId(station);
    run(drivetrain.pointWheels(Rotation2d.ZERO), 0.1);
    DriverStationSim.setEnabled(true);
  }

  /** Runs a command for some seconds, or until it finishes. Returns how long that took. */
  double run(Command command, double seconds) {
    command.initialize();
    long start = System.nanoTime();
    int steps = (int) Math.round(seconds / SwerveSimulation.PERIOD);
    int i = 0;
    boolean finished = false;
    // CTRE's simulation runs in real time, so this does too.
    for (; i < steps && !finished; i++) {
      long due = start + (long) (i * SwerveSimulation.PERIOD * 1e9);
      while (System.nanoTime() < due) {
        Thread.onSpinWait();
      }
      Unmanaged.feedEnable(100);
      simulation.update();
      drivetrain.measure();
      if (i % 4 == 0) {
        DriverStationSim.notifyNewData();
        RobotState.refreshData();
        command.execute();
        drivetrain.periodic();
        every20ms.run();
        finished = command.isFinished();
      }
    }
    command.end(!finished);
    return i * SwerveSimulation.PERIOD;
  }

  /** Something extra to do during {@link #run}, such as recording. */
  Runnable every20ms = () -> {};
}
