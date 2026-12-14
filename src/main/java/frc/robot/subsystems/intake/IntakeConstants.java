package frc.robot.subsystems.intake;

import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;

public class IntakeConstants {
  public static final Rotation2d pivotMaxLimit = Rotation2d.fromRotations(0.24);
  public static final Rotation2d pivotMinLimit = Rotation2d.fromRotations(-0.05);

  public record RollerHardware(int leftRollerID, int rightRollerID, double gearing) {}

  public record PivotHardware(int pivotID, double gearing) {}

  public record PivotGains(
      double p,
      double i,
      double d,
      double s,
      double v,
      double a,
      double g,
      double maxVelocityRotationsPerSecond,
      double maxAccelerationRotationsPerSecondSquared,
      double jerkRotationsPerSecondCubed) {}

  public record RollerTalonFXConfiguration(
      boolean invert,
      boolean enableStatorCurrentLimit,
      boolean enableSupplyCurrentLimit,
      double statorCurrentLimitAmps,
      double supplyCurrentLimitAmps,
      double peakForwardVoltage,
      double peakReverseVoltage,
      NeutralModeValue neutralMode) {}

  public record PivotTalonFXConfiguration(
      boolean invert,
      boolean enableStatorCurrentLimit,
      boolean enableSupplyCurrentLimit,
      double statorCurrentLimitAmps,
      double supplyCurrentLimitAmps,
      double peakForwardVoltage,
      double peakReverseVoltage,
      NeutralModeValue neutralMode) {}

  public record IntakeSimulationConfiguration(DCMotor motorType, double measurementStdDevs) {}

  public static RollerHardware rollerHardware = new RollerHardware(40, 41, 3 * (24d / 18d));

  public static PivotHardware pivotHardware = new PivotHardware(42, 24d / 1d);

  public static PivotGains pivotGains =
      new PivotGains(
          25,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0
          );

  public static final PivotTalonFXConfiguration kPivotMotorConfiguration =
      new PivotTalonFXConfiguration(
          true,
          true,
          true,
          60.0,
          50.0,
          12.0,
          -12.0,
          NeutralModeValue.Brake);

  public static final RollerTalonFXConfiguration kRollerMotorConfiguration =
      new RollerTalonFXConfiguration(
          true,
          true,
          true,
          80.0,
          60.0,
          12.0,
          -12.0,
          NeutralModeValue.Coast);

  public static final IntakeSimulationConfiguration pivotSimulationConfiguration =
      new IntakeSimulationConfiguration(DCMotor.getKrakenX60(1), 0.002);
  public static final IntakeSimulationConfiguration rollerSimulationConfiguration =
      new IntakeSimulationConfiguration(DCMotor.getKrakenX60(1), 0.002);
  public static final double kStatusSignalUpdateFrequencyHz = 100.0;
}