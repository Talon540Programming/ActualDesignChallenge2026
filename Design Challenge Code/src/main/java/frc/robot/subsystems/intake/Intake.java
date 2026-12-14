package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.LoggedTunableNumber;
import java.util.StringJoiner;
import org.littletonrobotics.junction.Logger;

/**
 * Fixed roller intake that pulls the football off the platform while the driver holds a button.
 *
 * <p>No beam break, on purpose: the intake has enough room that the football can't overfeed, so
 * there is no game-piece sensor or "ball detected" logic. The stator current limit protects the
 * motor if the driver keeps holding the button after the ball is in.
 *
 * <p>If testing shows the ball overfeeding, a beam break (DIO IR break-beam or CTRE CANrange) can
 * be added through the IO layer. Another option with no extra hardware is to treat "high stator
 * current + low roller RPM while running" as "ball is in" and rumble the controller. Do not
 * implement either of these now.
 */
public class Intake extends SubsystemBase {
  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

  private final LoggedTunableNumber intakeVolts =
      new LoggedTunableNumber("Intake/Volts", IntakeConstants.INTAKE_VOLTS);
  private final LoggedTunableNumber statorLimitAmps =
      new LoggedTunableNumber("Intake/StatorLimitAmps", IntakeConstants.STATOR_CURRENT_LIMIT_AMPS);

  private double requestedVolts = 0.0;
  private double appliedStatorLimitAmps = IntakeConstants.STATOR_CURRENT_LIMIT_AMPS;

  // Shown in Elastic's Alerts widget (/SmartDashboard/Alerts).
  private final Alert disconnectedAlert =
      new Alert(
          "Intake motor disconnected (CAN ID "
              + IntakeConstants.CAN_ID
              + ", bus "
              + IntakeConstants.CAN_BUS
              + "): check wiring and CAN ID",
          AlertType.kError);
  private final Alert faultAlert = new Alert("Intake motor fault", AlertType.kWarning);

  public Intake(IntakeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);

    LoggedTunableNumber.ifChanged(
        hashCode(),
        values -> {
          appliedStatorLimitAmps =
              MathUtil.clamp(
                  values[0],
                  IntakeConstants.STATOR_LIMIT_MIN_AMPS,
                  IntakeConstants.STATOR_LIMIT_MAX_AMPS);
          io.setCurrentLimit(appliedStatorLimitAmps);
        },
        statorLimitAmps);

    disconnectedAlert.set(!inputs.motorConnected);
    String faults = activeFaults();
    faultAlert.setText("Intake motor fault: " + faults);
    faultAlert.set(!faults.isEmpty());

    Logger.recordOutput("Intake/Running", requestedVolts > 0.0);
    Logger.recordOutput("Intake/RequestedVolts", requestedVolts);
    Logger.recordOutput("Intake/StatorLimitAmps", appliedStatorLimitAmps);
  }

  /** Names of the motor controller faults that are active right now, or "" if none. */
  private String activeFaults() {
    StringJoiner faults = new StringJoiner(", ");
    if (inputs.hardwareFault) faults.add("hardware");
    if (inputs.overTempFault) faults.add("over temperature");
    if (inputs.undervoltageFault) faults.add("undervoltage");
    if (inputs.bootDuringEnableFault) faults.add("rebooted while enabled");
    if (inputs.unlicensedFeatureFault) faults.add("Phoenix Pro feature used without license");
    return faults.toString();
  }

  /**
   * Runs the rollers open-loop. Clamped to 0..INTAKE_MAX_VOLTS: the intake never runs outward, so a
   * negative tunable value just leaves the rollers stopped.
   */
  private void setVoltage(double volts) {
    requestedVolts = MathUtil.clamp(volts, 0.0, IntakeConstants.INTAKE_MAX_VOLTS);
    io.setVoltage(requestedVolts);
  }

  /** Stops the rollers. The motor is in brake mode so the ball doesn't roll back out. */
  public void stop() {
    requestedVolts = 0.0;
    io.stop();
  }

  /**
   * Hold-to-run: runs the rollers at the tunable intake voltage while scheduled and never ends on
   * its own; stops in brake mode when interrupted. The voltage is read when the command starts, so
   * a new value from Elastic applies the next time the button is held. Bind with whileTrue.
   */
  public Command intakeCommand() {
    return startEnd(() -> setVoltage(intakeVolts.get()), this::stop).withName("Intake");
  }
}
