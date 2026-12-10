package frc.robot.subsystems.transfer;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.system.plant.DCMotor;

public class TransferConstants {
    public record TransferHardware(int id, double gearing) {}

    public record TransferGains(
            double p,
            double i,
            double d,
            double s,
            double v,
            double a,
            double g,
            double maxVelocityRotationsPerSecond,
            double maxAccelerationRotationsPerSecondSquared) {
    }

    public record TransferTalonFXConfiguration(
            boolean invert,
            boolean enableStatorCurrentLimit,
            boolean enableSupplyCurrentLimit,
            double statorCurrentLimitAmps,
            double supplyCurrentLimitAmps,
            double peakForwardVoltage,
            double peakReverseVoltage,
            NeutralModeValue neutralMode) {
    }

    public record TransferSimulationConfiguration(DCMotor motorType, double measurementStdDevs) {
    }

    public static TransferGains transferGains = new TransferGains(60, 0, 0, 0.5, 0, 0, 0, 1000000, 100000000);

    public static TransferTalonFXConfiguration transferTalonFXConfiguration = new TransferTalonFXConfiguration(
        true, 
        true,
        true,
        60,
        50,
        12, 
        -12,
        NeutralModeValue.Brake);

    public static TransferSimulationConfiguration transferSimulationConfiguration = 
        new TransferSimulationConfiguration(DCMotor.getKrakenX60(1), 0.002);

    public static final double statusSignalUpdateFrequency = 100;
}
