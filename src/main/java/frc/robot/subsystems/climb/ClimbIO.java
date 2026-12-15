package frc.robot.subsystems.climb;

public interface ClimbIO {
    
    public class ClimbIOInputs {

        public boolean isMotorConnected = false;
        public double positionMeters = 0.0;
        public double appliedVoltage = 0.0;
        public double supplyCurrentAmps = 0.0;
        public double statorCurrentAmps = 0.0;
        public double temperatureCelsius = 0.0;
    }

    public default void updateInputs(ClimbIOInputs inputs) {}

    public default void setVoltage(double volts) {}

    public default void setPosition(double position) {}

    public default void stop() {}

    public default void setBrakeMode(boolean brakesEnabled) {}


}
