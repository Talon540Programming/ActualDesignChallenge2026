// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final Intake m_intake;

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        m_intake = new Intake(new IntakeIOTalonFX());
        break;
      case SIM:
        IntakeIOSim intakeSim = new IntakeIOSim();
        m_intake = new Intake(intakeSim);
        // SIM only: dashboard button that puts a pretend football in the platform pocket. It loads
        // the simulated rollers (IntakeIOSim) and can never affect the real robot.
        SmartDashboard.putData(
            "Sim/Place Football",
            Commands.runOnce(intakeSim::placeFootball).ignoringDisable(true).withName("Place"));
        break;
      default:
        // Replay: inputs come from the log, so the IO does nothing.
        m_intake = new Intake(new IntakeIO() {});
        break;
    }

    // Configure the trigger bindings
    configureBindings();
  }

  /** Maps controller buttons to commands. */
  private void configureBindings() {
    // Hold right bumper to run the intake rollers; release to stop (brake).
    m_driverController.rightBumper().whileTrue(m_intake.intakeCommand());
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // No autonomous routine yet.
    return Commands.none();
  }
}
