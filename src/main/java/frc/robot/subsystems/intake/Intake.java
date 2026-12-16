package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

//multiple errors regarding autolog- how to solve?

public class Intake extends SubsystemBase{
    public enum IntakeState {
        STOWED(() -> Rotation2d.fromRotations(0.0), 0),
        DEPLOYED(() -> Rotation2d.fromRotations(0.23), 0),
        INTAKING(() -> Rotation2d.fromRotations(0.27), -12),
        OUTTAKING(() -> Rotation2d.fromRotations(0.27), 12);
        
        private Supplier<Rotation2d> pivotPos;
        private double rollerVol;

        private IntakeState(Supplier<Rotation2d> pivot, double roller) {
            pivotPos = pivot;
            rollerVol = roller;
        }

        public Rotation2d getPivotPos() {return pivotPos.get();}
        public double getRollerVol() {return rollerVol;}
    }

    public IntakeState intakeState;
    private Rotation2d pivotGoal;
    private Supplier<IntakeState> intakeStateSupplier;
    private final IntakeRollerIO rollerHardware;
    private final IntakeRollerIOInputsAutoLogged rollerInputs = new IntakeRollerIOInputsAutoLogged();
    private final IntakePivotIO pivotHardware;
    private final IntakePivotIOInputsAutoLogged pivotInputs = new IntakePivotIOInputsAutoLogged();
    public boolean wasIntakingBefore = false;

    public Intake(
    IntakeRollerIO rollerIO,
    IntakePivotIO pivotIO, 
    Supplier<Pose2d> poseSupplier, 
    Supplier<ChassisSpeeds> fieldsSpeedsSupplier, 
    Supplier<Boolean> intakeButtonSupplier) {
        rollerHardware = rollerIO;
        pivotHardware = pivotIO;
        intakeState = IntakeState.STOWED;
        intakeStateSupplier = () -> getIntakeState();
        oldIntakeStateSupplier = intakeStateSupplier;
    }

    @Override
    public void periodic() {
        rollerHardware.updateInputs(rollerInputs);
        pivotHardware.updateInputes(pivotInputs);
        Logger.processInputs("Intake/Inputs/Roller", rollerInputs);
        Logger.processInputs("Intake/Inputs/Pivot", pivotInputs);
        Logger.recordOutput("Intake/RollerVelocityRotPerSec", rollerInputs.velocityRotPerSec);
        Logger.recordOutput("Intake/PivotVelocityRotPerSec", pivotInputs.velocityRotPerSec);

        switch (intakeState) {
            case STOWED:
                pivotGoal = intakeState.getPivotPos();
                break;
            case DEPLOYED:
                pivotGoal = intakeState.getPivotPos();
                break;
            case INTAKING:
                pivotGoal = intakeState.getPivotPos();
                break;
            case OUTTAKING:
                pivotGoal = intakeState.getPivotPos();
                break;
            default:
                pivotGoal = IntakeState.DEPLOYED.getPivotPos();
                break;
        }
    }
    
    public void setIntakeState(IntakeState state) {
        intakeState = state;
    }

    public void setPivotPosition(Rotation2d goal) {
        pivotHardware.setPosition(goal);
    }

    public void setPivotVoltage(double voltage) {
        pivotHardware.setVoltage(voltage);
    }

    public void setRollerVoltage(double voltage) {
        rollerHardware.setVoltage(voltage);
    }

    @AutoLogOutput(key = "Intake/POSITIONDEGREES")
        public double getPivotPositionDegrees() {
        return pivotHardware.getPosition().abs(Degrees);
    }

    public void stopRollers() {
        rollerHardware.stop();
    }

    public void stopPivot() {
        pivotHardware.stop();
    }

    public void setPivotBrakeMode(boolean enableBrake) {
        pivotHardware.setBrakeMode(enableBrake);
    }

    public void setRollerBrakeMode(boolean enableBrake) {
        rollerHardware.setBrakeMode(enableBrake);
    }

    public boolean getWasIntake() {
        return wasIntakingBefore;
    }

    @AutoLogOutput(key = "States/IntakeState")
    public IntakeState getIntakeState() {
        return intakeState;
    }

    @AutoLogOutput(key = "Intake/Pivot/Rotations")
    public double getIntakePosition() {
        return pivotHardware.getPosition().in(Rotations);
    }

    @AutoLogOutput(key = "Intake/Pivot/Goal")
    public double getIntakeGoal() {
        return intakeState.getPivotPos().getRotations();
    }
}