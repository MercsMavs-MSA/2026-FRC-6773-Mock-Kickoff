package frc.robot.subsystems.transfer;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.subsystems.transfer.TransferConstants.TransferHardware;
import frc.robot.subsystems.transfer.TransferConstants.TransferHardware.TransferSimulationConfiguration;

public class TransferIOSim implements TransferIO {

  private final double kLoopPeriodSec;

  private final DCMotorSim transferMotor;

  private double appliedVoltage = 0.0;

  public TransferIOSim(
      double loopPeriodSec,
      TransferHardware hardware,
      TransferSimulationConfiguration configuration) {
    transferMotor =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                configuration.motorType(), configuration.measurementStdDevs(), hardware.gearing()),
            configuration.motorType());
    kLoopPeriodSec = loopPeriodSec;
  }

  @Override
  public void updateInputs(TransferIOInputs inputs) {
    transferMotor.update(kLoopPeriodSec);
    inputs.transferMotorConnected = true;
    inputs.velocityRotPerSec = transferMotor.getAngularVelocity().in(RotationsPerSecond);
    inputs.position = Rotation2d.fromRadians(transferMotor.getAngularPositionRad());
    inputs.appliedVoltage = appliedVoltage;
    inputs.statorCurrentAmps = 0;
    inputs.supplyCurrentAmps = 0;
    inputs.temperatureCelsius = 0;
  }

  @Override
  public void setVoltage(double volts) {
    appliedVoltage = MathUtil.clamp(volts, -12, 12);
    transferMotor.setInputVoltage(appliedVoltage);
  }

  @Override
  public void setPosition(Rotation2d position) {
    transferMotor.setAngle(position.getRadians());
  }

  @Override
  public Angle getPosition() {
    return transferMotor.getAngularPosition();
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }
}
