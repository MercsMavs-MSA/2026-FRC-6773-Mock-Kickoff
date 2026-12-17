package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.subsystems.elevator.ElevatorConstants.ElevatorHardware;

public class ElevatorIOTalonFX implements ElevatorIO {

  private final TalonFX rightMotor;
  private final TalonFX leftMotor;
  private final TalonFXConfiguration motorConfig = new TalonFXConfiguration();
  private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0).withSlot(0);
  private final VoltageOut voltageRequest = new VoltageOut(0);

  private final StatusSignal<Angle> positionRotations;
  private final StatusSignal<AngularVelocity> velocityRPS;
  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> supplyCurrent;
  private final StatusSignal<Current> statorCurrent;
  private final StatusSignal<Temperature> temperature;

  public ElevatorIOTalonFX(ElevatorHardware hardware) {
    rightMotor = new TalonFX(hardware.rightMotorID());
    leftMotor = new TalonFX(hardware.leftMotorID());

    motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    motorConfig.Feedback.SensorToMechanismRatio = hardware.gearRatio();
    motorConfig.CurrentLimits.SupplyCurrentLimit = 0;
    motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    motorConfig.Slot0.kP = ElevatorConstants.kP;
    motorConfig.Slot0.kI = ElevatorConstants.kI;
    motorConfig.Slot0.kD = ElevatorConstants.kD;
    motorConfig.Slot0.kS = ElevatorConstants.kS;
    motorConfig.Slot0.kV = ElevatorConstants.kV;
    motorConfig.Slot0.kA = ElevatorConstants.kA;
    motorConfig.Slot0.kG = ElevatorConstants.kG;

    rightMotor.getConfigurator().apply(motorConfig);
    leftMotor.getConfigurator().apply(motorConfig);
    leftMotor.setControl(new Follower(hardware.rightMotorID(), MotorAlignmentValue.Aligned));

    positionRotations = rightMotor.getPosition();
    velocityRPS = rightMotor.getVelocity();
    appliedVolts = rightMotor.getMotorVoltage();
    supplyCurrent = rightMotor.getSupplyCurrent();
    statorCurrent = rightMotor.getStatorCurrent();
    temperature = rightMotor.getDeviceTemp();
  }

  public void updateInputs(ElevatorIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        positionRotations, velocityRPS, appliedVolts, supplyCurrent, statorCurrent, temperature);

    inputs.angularVelocity = RotationsPerSecond.of(velocityRPS.getValueAsDouble());
    inputs.appliedVoltage = appliedVolts.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
    inputs.temperatureCelsius = temperature.getValueAsDouble();
    inputs.position = Rotations.of(positionRotations.getValueAsDouble());
  }

  public void setPosition(double positionRotations) {
    rightMotor.setControl(motionMagicRequest.withPosition(positionRotations));
  }

  public void setVoltage(double volts) {
    rightMotor.setControl(voltageRequest.withOutput(volts));
  }

  public void stop() {
    rightMotor.stopMotor();
  }

  public void resetPosition(double positionRotations) {
    rightMotor.setPosition(positionRotations);
  }

  public void setGains(double p, double i, double d, double g, double s, double v, double a) {
    motorConfig.Slot0.kP = p;
    motorConfig.Slot0.kI = i;
    motorConfig.Slot0.kD = d;
    motorConfig.Slot0.kG = g;
    motorConfig.Slot0.kS = s;
    motorConfig.Slot0.kV = v;
    motorConfig.Slot0.kA = a;
    rightMotor.getConfigurator().apply(motorConfig.Slot0);
  }
}
