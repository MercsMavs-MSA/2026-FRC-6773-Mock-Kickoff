package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Rotations;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer.LiveConstants;
import org.littletonrobotics.junction.Logger;

public class Elevator extends SubsystemBase {

  public enum ElevatorState {
    STOWED,
    L1,
    L2,
    L3,
    STELLAR,
    MANUAL
  }

  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  private ElevatorState currentState = ElevatorState.STOWED;
  private double targetPosition = ElevatorConstants.STOWED_POSITION;

  public Elevator(ElevatorIO io) {
    this.io = io;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);

    switch (currentState) {
      case STOWED:
        targetPosition = ElevatorConstants.STOWED_POSITION;
        break;
      case L1:
        targetPosition = ElevatorConstants.L1_POSITION;
        break;
      case L2:
        targetPosition = ElevatorConstants.L2_POSITION;
        break;
      case L3:
        targetPosition = ElevatorConstants.L3_POSITION;
        break;
      case STELLAR:
        targetPosition = ElevatorConstants.STELLAR_POSITION;
        break;
      case MANUAL:
        if (LiveConstants.dpadUp) {
          targetPosition += ElevatorConstants.MANUAL_STEP;
        } else if (LiveConstants.dpadDown) {
          targetPosition -= ElevatorConstants.MANUAL_STEP;
        }
        break;
    }

    targetPosition =
        MathUtil.clamp(
            targetPosition, ElevatorConstants.MIN_POSITION, ElevatorConstants.MAX_POSITION);

    io.setPosition(targetPosition);

    Logger.recordOutput("Elevator/State", currentState.toString());
    Logger.recordOutput("Elevator/TargetPosition", targetPosition);
    Logger.recordOutput("Elevator/AtSetpoint", atSetpoint());
  }

  public void setState(ElevatorState state) {
    if (state == ElevatorState.MANUAL && currentState != ElevatorState.MANUAL) {
      targetPosition = inputs.position.in(Rotations);
    }
    this.currentState = state;
  }

  public ElevatorState getState() {
    return currentState;
  }

  public boolean atSetpoint() {
    return Math.abs(inputs.position.in(Rotations) - targetPosition)
            <= ElevatorConstants.POSITION_TOLERANCE
            || Math.abs(inputs.position.in(Rotations) - targetPosition)
            >= ElevatorConstants.POSITION_TOLERANCE;
  }

  public Command setStateCommand(ElevatorState state) {
    return Commands.runOnce(() -> setState(state), this);
  }
}
