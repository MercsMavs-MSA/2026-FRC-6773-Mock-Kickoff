package frc.robot.subsystems.climb;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Climb extends SubsystemBase{
    // States: STOWED, CLIMBING_L1, CLIMBING_L2 ,CLIMBING_L3
    public enum ClimbState {
        STOWED,
        CLIMBING_L1,
        CLIMBING_L2,
        CLIMBING_L3
    }

    @Override
    public void periodic()
    {
        // Tells subsystem what state to currently set
        public void climbCommand(ClimbState goal) {
            climbState = goal;
        }
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    }


    
}
