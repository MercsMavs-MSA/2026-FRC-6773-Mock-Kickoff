package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.InchesPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;
import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {

  @AutoLog
  public static class ElevatorIOInputs {
    public Angle position = Rotations.of(0);
    public AngularVelocity angularVelocity = RotationsPerSecond.of(0);
    public LinearVelocity linearVelocity = InchesPerSecond.of(0);
    public double appliedVoltage = 0;
    public double supplyCurrentAmps = 0;
    public double statorCurrentAmps = 0;
    public double temperatureCelsius = 0;
  }

  public default void updateInputs(ElevatorIOInputs inputs) {}

  public default void setPosition(double positionInches) {}

  public default void setVoltage(double voltage) {}

  public default void stop() {}

  public default void resetPosition(double positionInches) {}

  public default void setGains(
      double p, double i, double d, double g, double s, double v, double a) {}
}
