package frc.robot.subsystems.intake;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

/** Fixed roller intake that pulls the football off the platform while the driver holds a button. */
public class Intake extends SubsystemBase {
  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

  private final LoggedTunableNumber kP = new LoggedTunableNumber("Intake/kP", IntakeConstants.KP);
  private final LoggedTunableNumber kI = new LoggedTunableNumber("Intake/kI", IntakeConstants.KI);
  private final LoggedTunableNumber kD = new LoggedTunableNumber("Intake/kD", IntakeConstants.KD);
  private final LoggedTunableNumber kS = new LoggedTunableNumber("Intake/kS", IntakeConstants.KS);
  private final LoggedTunableNumber kV = new LoggedTunableNumber("Intake/kV", IntakeConstants.KV);
  private final LoggedTunableNumber velocitySetpointRpm =
      new LoggedTunableNumber("Intake/VelocitySetpointRPM", IntakeConstants.INTAKE_VELOCITY_RPM);

  private final LoggedTunableNumber footballCurrentAmps =
      new LoggedTunableNumber(
          "Intake/FootballCurrentAmps", IntakeConstants.FOOTBALL_CURRENT_THRESHOLD_AMPS);
  private final LoggedTunableNumber footballDebounceSecs =
      new LoggedTunableNumber(
          "Intake/FootballDebounceSecs", IntakeConstants.FOOTBALL_DEBOUNCE_SECONDS);
  private final LoggedTunableNumber spinUpIgnoreSecs =
      new LoggedTunableNumber("Intake/SpinUpIgnoreSecs", IntakeConstants.SPIN_UP_IGNORE_SECONDS);

  private double setpointRpm = 0.0;

  private final Timer runningTimer = new Timer();
  private Debouncer footballDebouncer =
      new Debouncer(IntakeConstants.FOOTBALL_DEBOUNCE_SECONDS, DebounceType.kRising);
  private boolean hasFootball = false;

  public Intake(IntakeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);

    LoggedTunableNumber.ifChanged(
        hashCode(), values -> io.setPID(values[0], values[1], values[2], values[3], values[4]),
        kP, kI, kD, kS, kV);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        values -> footballDebouncer = new Debouncer(values[0], DebounceType.kRising),
        footballDebounceSecs);

    // A football squeezed between the rollers makes the motor work harder, so stator current jumps.
    // Spin-up also draws a lot of current, so ignore the first moments after the button is pressed.
    boolean pastSpinUp = setpointRpm > 0.0 && runningTimer.hasElapsed(spinUpIgnoreSecs.get());
    boolean currentSpike = pastSpinUp && inputs.statorCurrentAmps > footballCurrentAmps.get();
    if (footballDebouncer.calculate(currentSpike)) {
      hasFootball = true;
    }

    Logger.recordOutput("Intake/SetpointRPM", setpointRpm);
    Logger.recordOutput("Intake/CurrentSpike", currentSpike);
    Logger.recordOutput("Intake/HasFootball", hasFootball);
  }

  private void setVelocity(double rpm) {
    setpointRpm = rpm;
    io.setVelocity(rpm);
  }

  /** Stops the rollers. The motor is in brake mode so the ball doesn't roll back out. */
  public void stop() {
    setpointRpm = 0.0;
    io.stop();
  }

  /** True once the rollers have felt a football come through. Stays true until cleared. */
  public boolean hasFootball() {
    return hasFootball;
  }

  /** Runs the rollers at the tunable setpoint while scheduled, then stops. Bind with whileTrue. */
  public Command intakeCommand() {
    return startRun(runningTimer::restart, () -> setVelocity(velocitySetpointRpm.get()))
        .finallyDo(this::stop)
        .withName("Intake");
  }

  /** Forgets the football, e.g. after it is taken out of the robot. Runs while disabled. */
  public Command clearFootballCommand() {
    return Commands.runOnce(() -> hasFootball = false).ignoringDisable(true).withName("Clear");
  }
}
