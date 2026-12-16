package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeRollerIO {
  @AutoLog
  public static class IntakeRollerIOInputs {
    public boolean isMotorConnected = false;
    public double velocityRotPerSec = 0.0;
    public double appliedVoltage = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double statorCurrentAmps = 0.0;
    public double temperatureCelsius = 0.0;
  }
  
  /*** @param inputs ***/
  public default void updateInputs(IntakeRollerIOInputs inputs) {}

  /*** @param volts ***/
  public default void setVoltage(double volts) {}

  public default void stop() {}

  /*** @param enableBrake ***/
  public default void setBrakeMode(boolean enableBrake) {}
}