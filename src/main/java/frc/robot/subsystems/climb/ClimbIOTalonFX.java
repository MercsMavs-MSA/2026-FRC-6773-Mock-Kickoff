package frc.robot.subsystems.climb;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.subsystems.climb.ClimbConstants.ClimbGains;
import frc.robot.subsystems.climb.ClimbConstants.ClimbHardware;
import frc.robot.subsystems.climb.ClimbConstants.ClimbTalonFXConfiguration;

public class ClimbIOTalonFX implements ClimbIO{

    private final TalonFX climbMotor;

    private NeutralModeValue currentMode;

    private TalonFXConfiguration motorConfiguration = new TalonFXConfiguration();


    private final VoltageOut voltsControl = new VoltageOut(0);
    private final PositionVoltage posControl = new PositionVoltage(0);

    private StatusSignal<Angle> position;
    private StatusSignal<AngularVelocity> velocityRotationsPerSec;
    private StatusSignal<Current> supplyCurrentAmps;
    private StatusSignal<Current> statorCurrentAmps;
    private StatusSignal<Temperature> temperatureCelsius;
    private StatusSignal<Voltage> appliedVolts;

    public ClimbIOTalonFX(ClimbHardware hardware, ClimbTalonFXConfiguration configs, ClimbGains gains, double statusUpdateFrequency) {
        
        // add gearing defined in constants 
        climbMotor = new TalonFX(hardware.motorID());

        motorConfiguration.Slot0.kP = gains.p();
        motorConfiguration.Slot0.kI = gains.i();
        motorConfiguration.Slot0.kD = gains.d();
        motorConfiguration.Slot0.kS = gains.s();
        motorConfiguration.Slot0.kV = gains.v();
        motorConfiguration.Slot0.kA = gains.a();
        motorConfiguration.Slot0.kG = gains.g();

        motorConfiguration.CurrentLimits.SupplyCurrentLimit = configs.supplyCurrentAmps();
        motorConfiguration.CurrentLimits.SupplyCurrentLimitEnable = configs.enableSupplyCurrentLimit();
        motorConfiguration.CurrentLimits.StatorCurrentLimit = configs.statorCurrentLimitAmps();
        motorConfiguration.CurrentLimits.StatorCurrentLimitEnable = configs.enableStatorCurrentLimit();

        motorConfiguration.MotorOutput.NeutralMode = configs.neutralMode();
        motorConfiguration.MotorOutput.Inverted = configs.invert() ? InvertedValue.CounterClockwise_Positive : InvertedValue.Clockwise_Positive;

        climbMotor.setPosition(0);

        motorConfiguration.Feedback.SensorToMechanismRatio = hardware.gearing();

        motorConfiguration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;

        climbMotor.getConfigurator().apply(motorConfiguration, 1)

        position = climbMotor.getPosition();
        velocityRotationsPerSec = climbMotor.getVelocity();
        supplyCurrentAmps = climbMotor.getSupplyCurrent();
        statorCurrentAmps = climbMotor.getStatorCurrent();
        temperatureCelsius = climbMotor.getDeviceTemp();
        appliedVolts = climbMotor.getMotorVoltage();

        BaseStatusSignal.setUpdateFrequencyForAll(
            ClimbConstants.statusSignalUpdateFrequency,
            position,
            velocityRotationsPerSec,
            supplyCurrentAmps,
            statorCurrentAmps,
            temperatureCelsius,
            appliedVolts);
    }

    @Override
    public void updateInputs(ClimbIO inputs) {
        inputs.isMotorConnected = BaseStatusSignal.refreshAll(position, velocityRotationsPerSec, supplyCurrentAmps, statorCurrentAmps, temperatureCelsius, appliedVolts).isOK();

        inputs.position = rotationsToMeters(position.getValueAsDouble());
        inputs.velocityRotationsPerSec = rotationsToMeters(velocityRotationsPerSec.getValueAsDouble());
        inputs.supplyCurrentAmps = supplyCurrentAmps.getValueAsDouble();
        inputs.statorCurrentAmps = statorCurrentAmps.getValueAsDouble();
        inputs.temperatureCelsius = temperatureCelsius.getValueAsDouble();
        inputs.appliedVoltage = appliedVolts.getValueAsDouble();
    }

    @Override
    public void setVoltage(double voltage) {
        climbMotor.setControl(voltsControl.withOutput(voltage));
    }

    @Override
    public void setPosition(double position) {
        climbMotor.setControl(posControl.withPosition(position));
    }

    @Override
    public void stop() {
        climbMotor.stopMotor();
    }

    @Override
    public void setBrakeMode(boolean brake) {
        // If brake == true, set to neutral mode to brake, else set to Coast
        climbMotor.setNeutralMode(brake ? NeutralModeValue.Brake : NeutralModeValue.Coast);
    }

}
