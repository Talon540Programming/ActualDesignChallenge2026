// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.Autos;
import frc.robot.commands.ExampleCommand;
import frc.robot.subsystems.ExampleSubsystem;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOReal;
import frc.robot.subsystems.intake.IntakeIOSim;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final ExampleSubsystem m_exampleSubsystem = new ExampleSubsystem();

  /** Real TalonFX hardware on the robot, physics sim on a laptop. */
  private final Intake m_intake =
      new Intake(RobotBase.isReal() ? new IntakeIOReal() : new IntakeIOSim());

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    configureBindings();
  }

  /** Trigger -> command mappings. */
  private void configureBindings() {
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
    new Trigger(m_exampleSubsystem::exampleCondition)
        .onTrue(new ExampleCommand(m_exampleSubsystem));

    // ---------------- Intake ----------------
    // Button numbers are what matter here: the Sim GUI's Keyboard 0 maps buttons 1-4 to Z, X, C, V
    // by default, and CommandXboxController names those a(), b(), x(), y(). So the keyboard letter
    // in each comment below is just the default mapping of that button number.
    //
    // Button 3 / keyboard C is deliberately unbound: it used to re-zero the pivot, and the intake is
    // now frame-fixed with nothing to zero.

    // Button 1 / keyboard Z - TOGGLE. Press to start intaking, press again to stop and go idle.
    // Also ends itself the moment the ball is detected; see Intake#intakeToggleCommand().
    m_driverController.a().toggleOnTrue(m_intake.intakeToggleCommand());

    // Button 2 / keyboard X - hold to reverse the rollers slowly and spit the football out.
    m_driverController.b().whileTrue(m_intake.outtakeCommand());

    // Button 4 / keyboard V - SIM ONLY: hold a football against the rollers so the real detection
    // code has something real to detect. Deliberately requires no subsystem: requiring the Intake
    // here would interrupt whichever intake command is running, which is the one thing this button
    // must not do.
    if (RobotBase.isSimulation()) {
      m_driverController
          .y()
          .whileTrue(
              Commands.startEnd(
                      () -> m_intake.setSimBallLoad(true), () -> m_intake.setSimBallLoad(false))
                  .ignoringDisable(true)
                  .withName("SimBallLoad"));
    }
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return Autos.exampleAuto(m_exampleSubsystem);
  }
}
