package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Set;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * Lets you test the intake from Elastic without a controller.
 *
 * <p>It does not drive the motor itself. It only "presses" the same forward/reverse buttons the
 * driver uses, so the real IntakeSubsystem state machine and its tunable numbers (ForwardVolts,
 * ReverseVolts, ...) are what actually get tested.
 *
 * <p>The test buttons only work while the robot is enabled AND (in Test mode OR the
 * Intake/Test/Enabled toggle is on), and never when connected to the FMS (a real match).
 */
public class IntakeTester extends SubsystemBase {
  private static final String TEST_TABLE = "/Intake/Test/";

  private final IntakeSubsystem intake;

  // ---------------- Elastic inputs ----------------
  // Extra switch so tests can also be run in Teleop on the practice field
  private final LoggedNetworkBoolean testEnabled =
      new LoggedNetworkBoolean(TEST_TABLE + "Enabled", false);
  // How long the Unjam test button runs the intake in reverse
  private final LoggedTunableNumber unjamTimeSec =
      new LoggedTunableNumber("Test/UnjamTimeSec", IntakeConstants.DEFAULT_UNJAM_TIME_SEC);

  public IntakeTester(IntakeSubsystem intake) {
    this.intake = intake;

    // Command buttons for Elastic (shown under /SmartDashboard/Intake/Test/...)
    SmartDashboard.putData("Intake/Test/Forward", forwardCommand());
    SmartDashboard.putData("Intake/Test/Reverse", reverseCommand());
    SmartDashboard.putData("Intake/Test/Unjam", unjamCommand());
    SmartDashboard.putData("Intake/Test/Stop", stopCommand());
  }

  /** True only when it is safe to run test commands. */
  public boolean isTestAllowed() {
    return !DriverStation.isFMSAttached()
        && DriverStation.isEnabled()
        && (DriverStation.isTest() || testEnabled.get());
  }

  // ============================================================
  // Test commands
  // ============================================================

  // Every test command requires this tester, so starting one cancels the one already running.
  // None of them require the intake itself, the same as the driver button commands.

  /** Runs the intake forward at Intake/Tuning/ForwardVolts until stopped. */
  public Command forwardCommand() {
    return heldCommand(true).withName("IntakeTestForward");
  }

  /** Runs the intake in reverse at Intake/Tuning/ReverseVolts until stopped. */
  public Command reverseCommand() {
    return heldCommand(false).withName("IntakeTestReverse");
  }

  /**
   * Runs the intake in reverse for Intake/Tuning/Test/UnjamTimeSec, then stops. This is the same
   * motor output the automatic unjam uses (-ReverseVolts).
   */
  public Command unjamCommand() {
    // defer() so the timeout picks up the latest UnjamTimeSec each time the button is pressed
    return Commands.defer(() -> heldCommand(false).withTimeout(unjamTimeSec.get()), Set.of(this))
        .withName("IntakeTestUnjam");
  }

  /** Releases both test "buttons" and cancels any running test command. Always allowed. */
  public Command stopCommand() {
    return Commands.runOnce(this::releaseAll, this).ignoringDisable(true).withName("IntakeTestStop");
  }

  /** Holds forward or reverse while the command runs and test mode stays allowed. */
  private Command heldCommand(boolean forward) {
    return Commands.startEnd(
            () -> {
              intake.setForwardHeld(forward);
              intake.setReverseHeld(!forward);
            },
            this::releaseAll,
            this)
        .onlyIf(this::isTestAllowed)
        .onlyWhile(this::isTestAllowed);
  }

  private void releaseAll() {
    intake.setForwardHeld(false);
    intake.setReverseHeld(false);
  }

  // ============================================================
  // Main loop
  // ============================================================

  @Override
  public void periodic() {
    Command running = getCurrentCommand();
    Logger.recordOutput("Intake/Test/Allowed", isTestAllowed());
    Logger.recordOutput("Intake/Test/RunningCommand", running != null ? running.getName() : "None");
  }
}
