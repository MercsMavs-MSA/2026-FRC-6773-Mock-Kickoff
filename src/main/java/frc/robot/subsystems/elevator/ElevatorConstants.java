package frc.robot.subsystems.elevator;

public final class ElevatorConstants {

  public static record ElevatorHardware(int rightMotorID, int leftMotorID, double gearRatio) {}

  public static final ElevatorHardware hardware = new ElevatorHardware(0, 0, 0.0);

  public static final double STOWED_POSITION = 0.0;
  public static final double L1_POSITION = 1;
  public static final double L2_POSITION = 2;
  public static final double L3_POSITION = 3;
  public static final double STELLAR_POSITION = 4;
  public static final double MIN_POSITION = 0;
  public static final double MAX_POSITION = 10;
  public static final double MANUAL_STEP = 0.1;
  public static final double POSITION_TOLERANCE = 0.1;

  public static final double kP = 0;
  public static final double kI = 0;
  public static final double kD = 0;
  public static final double kS = 0;
  public static final double kV = 0;
  public static final double kA = 0;
  public static final double kG = 0;
}
