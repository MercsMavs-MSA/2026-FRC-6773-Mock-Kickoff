package frc.robot.subsystems.climb;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.constants.*;

public class ClimbConstants {

    // basic components, but may neet to be adjusted/added on
    public record ClimbHardware(
        int motorID,
        double gearing
    ) {}

    public record ClimbGains(
        double p,
        double i,
        double d,
        double s,
        double g,
        double a,
        double maxVelocityRotationsPerSecond,
        double maxAccelerationRotationsPerSecondSquared,
        double jerkRotationsPerSecondCubed
    ) {}
    
    
    // Motor Configs
    public record ClimbTalonFXConfiguration(
        boolean invert,
        boolean enableStatorCurrentLimits,
        boolean enableSupplyCurrentLimits,
        double statorCurrentLimitAmps,
        double supplyCurrentLimitAmps,
        double peakForwardVoltage,
        double peakReverseVoltage,
        NeutralModeValue neutralMode
    ) {}


    public record ClimbSimulationConfiguration(
      DCMotor motorType,
      double momentOfInertiaJKgMetersSquared,
      double ligamentLengthMeters,
      Rotation2d minPosition,
      Rotation2d maxPosition,
      boolean simulateGravity,
      Rotation2d initialPosition,
      double measurementStdDevs
      ) {}

    
    public static final ClimbHardware climbHardware = new ClimbHardware( 0, 0);

    public static ClimbGains climbGains = new ClimbGains( 0, 0, 0, 0, 0, 0, 0, 0, 0);

    public static ClimbTalonFXConfiguration kClimbMotorConfiguration = new ClimbTalonFXConfiguration(true, true, true, 50, 30, 11, -11, NeutralModeValue.Brake);

    public static ClimbSimulationConfiguration kSimulationConfiguration = new ClimbSimulationConfiguration(
    DCMotor.getKrakenX60(2),
    0, 
    0, 
    true, 
    0.0, 
    0.0);

    public static final double statusSignalUpdateFrequency = 100.0;

}

