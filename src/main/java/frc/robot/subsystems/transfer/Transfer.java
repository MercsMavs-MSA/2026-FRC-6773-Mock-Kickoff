package frc.robot.subsystems.transfer;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer.LiveConstants;
import frc.robot.RobotContainer.LiveConstants.EndEffectorState;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Transfer extends SubsystemBase {

  public enum TransferState {
    IDLE,
    ACTIVE_EMPTY,
    ACTIVE_ONE_CORE,
    HELD_TWO_CORE,
    REVERSE;
  }

  public TransferState currTransferState;
  private final TransferIOInputsAutoLogged transferInputs = new TransferIOInputsAutoLogged();
  private final TransferIO transferIO;

  public Transfer(TransferIO transferIO) {
    currTransferState = TransferState.IDLE;
    this.transferIO = transferIO;
  }

  @Override
  public void periodic() {
    transferIO.updateInputs(transferInputs);
    Logger.processInputs("Transfer/Inputs", transferInputs);

    switch (currTransferState) {
      case IDLE:
        transferIO.stop();
        break;
      case ACTIVE_EMPTY:
        transferIO.setVoltage(8);
        if (LiveConstants.endEffectorState == EndEffectorState.HELD) {
          currTransferState = TransferState.ACTIVE_ONE_CORE;
        }
        break;
      case ACTIVE_ONE_CORE:
        transferIO.setVoltage(6);
        if (transferInputs.beamBreakTripped) {
          currTransferState = TransferState.HELD_TWO_CORE;
        }
        break;
      case HELD_TWO_CORE:
        transferIO.stop();
        break;
      case REVERSE:
        transferIO.setVoltage(-6);
        break;
    }
  }

  public void setTransferState(TransferState state) {
    currTransferState = state;
  }

  @AutoLogOutput(key = "States/TransferStates")
  public TransferState getTransferState() {
    return currTransferState;
  }
}
