package frc.robot.subsystems.climb;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Climb extends SubsystemBase {
  // States: STOWED, CLIMBING_L1, CLIMBING_L2 ,CLIMBING_L3
  public enum ClimbState {
    STOWED,
    CLIMBING_L1,
    CLIMBING_L2,
    CLIMBING_L3
  }

  private ClimbState currentState;
  private double currentPositionGoal;

  private final ClimbIOInputsAutoLogged climbIOInputs = new ClimbIOInputsAutoLogged();

  private final ClimbIO climbIO;

  public Climb(ClimbIO climbIO) {
    this.climbIO = climbIO;
    currentState = ClimbState.STOWED;
    currentPositionGoal = ClimbConstants.STOWED_POS;
  }

  @Override
  public void periodic() {

    climbIO.updateInputs(climbIOInputs);
    Logger.processInputs("Climb/Inputs", climbIOInputs);

    switch (currentState) {
      case STOWED:
        currentPositionGoal = ClimbConstants.STOWED_POS;
        break;
      case CLIMBING_L1:
        currentPositionGoal = ClimbConstants.CLIMBING_L1_POS;
        break;
      case CLIMBING_L2:
        currentPositionGoal = ClimbConstants.CLIMBING_L2_POS;
        break;
      case CLIMBING_L3:
        currentPositionGoal = ClimbConstants.CLIMBING_L3_POS;
        break;
    }
  }

  public void setClimbState(ClimbState state) {
    currentState = state;
  }

  public ClimbState getClimbState() {
    return currentState;
  }
}
