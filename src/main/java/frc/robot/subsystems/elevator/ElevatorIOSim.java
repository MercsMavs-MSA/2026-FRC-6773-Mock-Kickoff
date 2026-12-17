package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.InchesPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;

public class ElevatorIOSim implements ElevatorIO {

  private double positionRotations = 0;
  private double appliedVolts = 0;

  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.position = Rotations.of(positionRotations);
    inputs.angularVelocity = RotationsPerSecond.of(0.0);
    inputs.linearVelocity = InchesPerSecond.of(0.0);
    inputs.appliedVoltage = appliedVolts;
    inputs.supplyCurrentAmps = 0;
    inputs.statorCurrentAmps = 0;
    inputs.temperatureCelsius = 0;
  }

  public void setPosition(double positionRotations) {
    this.positionRotations = positionRotations;
  }

  public void setVoltage(double volts) {
    this.appliedVolts = volts;
  }

  public void stop() {
    this.appliedVolts = 0;
  }

  public void resetPosition(double positionRotations) {
    this.positionRotations = positionRotations;
  }
}
