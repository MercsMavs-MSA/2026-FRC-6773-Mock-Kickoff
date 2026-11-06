// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.DriveCommands;
import frc.robot.constants.Constants;
import frc.robot.constants.FieldConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.Drive.DriveState;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.drive.TunerConstants;
import java.util.Set;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;

  // Reactor Scoring Tracking
  public final ReactorTracker reactorTracker = new ReactorTracker();

  // Tracks which horizontal line index the robot is targeting (0 = L1_1, 4 = L1_5)
  private int alignmentIndex = 0;

  // Controller
  private final CommandXboxController driveController = new CommandXboxController(0);
  private final CommandXboxController opController = new CommandXboxController(1);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        break;
    }

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    // Set up SysId routines
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {

    Commands.run(reactorTracker::update).schedule();

    drive.setDriveState(DriveState.DRIVING);

    // Default command, normal field-relative drive (with auto x-lock)
    drive.setDefaultCommand(
        DriveCommands.joystickDriveXLock(
                drive,
                () -> -driveController.getLeftY(),
                () -> -driveController.getLeftX(),
                () -> -driveController.getRightX())
            .beforeStarting(() -> drive.setDriveState(DriveState.DRIVING)));

    // Reset gyro to 0° when B button is pressed
    driveController
        .b()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
                    drive)
                .ignoringDisable(true));

    driveController
        .a()
        .onTrue(
            Commands.defer(
                () ->
                    DriveCommands.driveToPosition(
                            drive,
                            new Pose2d(
                                FieldConstants.LinesVertical.reactorOuterEdge - 0.5,
                                FieldConstants.LinesHorizontal.horizontalReactorL1[alignmentIndex],
                                Rotation2d.k180deg))
                        .beforeStarting(() -> drive.setDriveState(DriveState.ALIGN_REACTOR))
                        .andThen(() -> drive.setDriveState(DriveState.ALIGNED))
                        .andThen(Commands.idle(drive).until(this::joystickMoved)),
                Set.of(drive)));

    driveController
        .a()
        .onFalse(
            Commands.runOnce(
                () -> {
                  if (drive.getDriveState() == DriveState.ALIGN_REACTOR) {
                    Command current = drive.getCurrentCommand();
                    if (current != null) current.cancel();
                  }
                }));

    driveController
        .rightBumper()
        .onTrue(
            Commands.runOnce(
                () -> {
                  alignmentIndex =
                      Math.min(
                          alignmentIndex + 1,
                          FieldConstants.LinesHorizontal.horizontalReactorL1.length - 1);
                  if (drive.getDriveState() == DriveState.ALIGNED) {
                    Command current = drive.getCurrentCommand();
                    if (current != null) current.cancel();
                  }
                }));

    driveController
        .leftBumper()
        .onTrue(
            Commands.runOnce(
                () -> {
                  alignmentIndex = Math.max(alignmentIndex - 1, 0);
                  if (drive.getDriveState() == DriveState.ALIGNED) {
                    Command current = drive.getCurrentCommand();
                    if (current != null) current.cancel();
                  }
                }));

    driveController
        .rightTrigger()
        .and(() -> drive.getDriveState() == DriveState.ALIGNED)
        .onTrue(Commands.runOnce(() -> reactorTracker.markScored(1, 19 - alignmentIndex)));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

  public int getAlignmentIndex() {
    return alignmentIndex;
  }

  private boolean joystickMoved() {
    return Math.hypot(driveController.getLeftX(), driveController.getLeftY()) > 0.1
        || Math.abs(driveController.getRightX()) > 0.1;
  }
}
