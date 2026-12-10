package frc.robot.subsystems.transfer;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.subsystems.transfer.TransferConstants.TransferGains;
import frc.robot.subsystems.transfer.TransferConstants.TransferHardware;
import frc.robot.subsystems.transfer.TransferConstants.TransferTalonFXConfiguration;

public class TransferIOTalonFX implements TransferIO {
    private final TalonFX transferMotor;

    private NeutralModeValue currentMode;

    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    private final PositionVoltage positionControl = new PositionVoltage(0);
    private final VoltageOut voltageControl = new VoltageOut(0);

    private StatusSignal<Angle> position;
    private StatusSignal<AngularVelocity> velocityRotPerSec;
    private StatusSignal<Current> supplyCurrentAmps;
    private StatusSignal<Current> statorCurrentAmps;
    private StatusSignal<Voltage> appliedVolts;
    private StatusSignal<Temperature> temperatureCelsius;

    public TransferIOTalonFX(
        String canbus,
        TransferHardware hardware,
        TransferGains gains,
        TransferTalonFXConfiguration config,
        double statusSignalUpdateFrequency
    ) {
        transferMotor = new TalonFX(hardware.id(), canbus);
        motorConfig.CurrentLimits.SupplyCurrentLimitEnable = config.enableSupplyCurrentLimit();
        motorConfig.CurrentLimits.SupplyCurrentLimit = config.supplyCurrentLimitAmps();
        motorConfig.CurrentLimits.StatorCurrentLimitEnable = config.enableStatorCurrentLimit();
        motorConfig.CurrentLimits.StatorCurrentLimit = config.statorCurrentLimitAmps();
        motorConfig.Voltage.PeakForwardVoltage = config.peakForwardVoltage();
        motorConfig.Voltage.PeakReverseVoltage = config.peakReverseVoltage();

        motorConfig.MotorOutput.NeutralMode = config.neutralMode();
        motorConfig.MotorOutput.Inverted = config.invert()
                ? InvertedValue.CounterClockwise_Positive
                : InvertedValue.Clockwise_Positive;
        motorConfig.Feedback.SensorToMechanismRatio = hardware.gearing();
        motorConfig.Feedback.RotorToSensorRatio = 1.0;

        motorConfig.Slot0.kP = gains.p();
        motorConfig.Slot0.kI = gains.i();
        motorConfig.Slot0.kD = gains.d();
        motorConfig.Slot0.kD = gains.s();
        motorConfig.Slot0.kV = gains.v();
        motorConfig.Slot0.kA = gains.a();
        motorConfig.Slot0.kD = gains.g();

        motorConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        motorConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        position = transferMotor.getPosition();
        velocityRotPerSec = transferMotor.getVelocity();
        supplyCurrentAmps = transferMotor.getSupplyCurrent();
        statorCurrentAmps = transferMotor.getStatorCurrent();
        temperatureCelsius = transferMotor.getDeviceTemp();

        BaseStatusSignal.setUpdateFrequencyForAll(
                statusSignalUpdateFrequency,
                position,
                velocityRotPerSec,
                appliedVolts,
                supplyCurrentAmps,
                supplyCurrentAmps,
                statorCurrentAmps,
                temperatureCelsius);

        transferMotor.optimizeBusUtilization(0.0, 1.0);
        transferMotor.getConfigurator().apply(motorConfig);
    }

    public TransferIOTalonFX(TransferHardware hardware, TransferGains gains, TransferTalonFXConfiguration config, double statusSignalUpdateFrequency) {
        this("rio", hardware, gains, config, statusSignalUpdateFrequency);
    }

    @Override
    public void updateInputs(TransferIOInputs inputs) {
        inputs.transferMotorConnected = BaseStatusSignal.refreshAll(
                position,
                velocityRotPerSec,
                appliedVolts,
                supplyCurrentAmps,
                supplyCurrentAmps,
                statorCurrentAmps,
                temperatureCelsius)
                .isOK();

        inputs.position = Rotation2d.fromRotations(position.getValueAsDouble());
        inputs.velocityRotPerSec = velocityRotPerSec.getValueAsDouble();
        inputs.appliedVoltage = appliedVolts.getValueAsDouble();
        inputs.supplyCurrentAmps = supplyCurrentAmps.getValueAsDouble();
        inputs.statorCurrentAmps = statorCurrentAmps.getValueAsDouble();
        inputs.temperatureCelsius = temperatureCelsius.getValueAsDouble();
    }

    @Override
    public void setVoltage(double volts) {
        transferMotor.setControl(voltageControl.withOutput(volts));
    }

    @Override
    public void setPosition(Rotation2d position) {
        transferMotor.setControl(positionControl.withPosition(position.getRotations()));
    }

    @Override
    public Angle getPosition() {
        return transferMotor.getPosition().getValue();
    }

    @Override
    public void stop() {
        transferMotor.stopMotor();
    }

    @Override
    public void setBrakeMode(boolean enableBrake) {
        NeutralModeValue newMode = enableBrake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
        if (currentMode != newMode) {
            transferMotor.setNeutralMode(newMode);
            currentMode = newMode;
        }
    }

}
