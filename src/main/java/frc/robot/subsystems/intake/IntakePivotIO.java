package frc.robot.subsystems.intake;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import org.littletonrobotics.junction.AutoLog;

public interface IntakePivotIO 
{
    @AutoLog
    public static class IntakePivotIOInputs 
    {
        public double velocityRotPerSec = 0.0;
        public boolean isMotorConnected = false;
        public Rotation2d position = Rotation2d.kZero;
        public double appliedVoltage = 0.0;
        public double supplyCurrentAmps = 0.0;
        public double statorCurrentAmps = 0.0;
        public double temperatureCelsius = 0.0;
    }

    public default void updateInputs(IntakePivotIOInputs inputs) {}
    public default void setVoltage(double volts) {}
    public default void setPosition(Rotation2d position) {}
    public default Angle getPosition() {return null;}
    public default void stop() {}
    public default void setBrakeMode(boolean enableBrake) {}
}