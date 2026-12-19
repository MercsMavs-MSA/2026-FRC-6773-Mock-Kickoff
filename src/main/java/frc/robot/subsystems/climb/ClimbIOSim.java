package frc.robot.subsystems.climb;

import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.subsystems.climb.ClimbConstants.ClimbGains;
import frc.robot.subsystems.climb.ClimbConstants.ClimbHardware;
import frc.robot.subsystems.climb.ClimbConstants.ClimbSimulationConfiguration;

public class ClimbIOSim implements ClimbIO {

  private final DCMotorSim climbMotorSim;

  private double appliedVoltage = 0.0;

  public ClimbIOSim(
      double kLoopPeriodSec,
      ClimbHardware hardware,
      ClimbSimulationConfiguration configuration,
      ClimbGains gains) {
    climbMotorSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                configuration.motorType(), configuration.measurementStdDevs(), hardware.gearing()),
            configuration.motorType());
  }

  @Override
  public void updateInputs(ClimbIOInputs inputs) {
    inputs.isMotorConnected = true;
    inputs.position = 0;
    inputs.appliedVoltage = appliedVoltage;
    inputs.supplyCurrentAmps = 0;
    inputs.statorCurrentAmps = 0;
    inputs.temperatureCelsius = 0;
  }

  @Override
  public void setVoltage(double voltage) {
    appliedVoltage = voltage;
  }

  @Override
  public void setPosition(double position) {
    climbMotorSim.setAngle(climbMotorSim.getAngularPositionRad());
  }

  @Override
  public void stop() {
    appliedVoltage = 0;
  }
}
