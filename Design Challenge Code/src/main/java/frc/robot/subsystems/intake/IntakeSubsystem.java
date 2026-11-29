package frc.robot.subsystems.intake;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

/**
 * Intake for the football-shaped game piece.
 *
 * <p>Hold the activation button (see {@link #intakeOrEjectCommand()}):
 *
 * <ul>
 *   <li>If no ball is held: spin in until the beam break sees the ball, then stop and remember
 *       that a ball is held. The motor stays stopped until the button is released.
 *   <li>If a ball is held: any press, even a quick tap, starts an eject that always runs to
 *       completion. It spins out until the beam break no longer sees the ball (plus a short extra
 *       time so the wheels can finish pushing it clear), then stops and remembers that no ball is
 *       held. Releasing the button does not interrupt it.
 *   <li>Releasing the button stops an intake attempt, e.g. when it misses the ball.
 * </ul>
 */
public class IntakeSubsystem extends SubsystemBase {
  private enum Goal {
    /** Motor stopped. */
    IDLE,
    /** Pulling a ball in until the beam break trips. */
    INTAKE,
    /** Pushing a ball out until the beam break clears. */
    EJECT
  }

  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
  private final Debouncer beamDebouncer =
      new Debouncer(IntakeConstants.beamDebounceSeconds, DebounceType.kBoth);
  private final Timer ejectTimer = new Timer();
  private final Timer ejectTotalTimer = new Timer();

  private Goal goal = Goal.IDLE;
  private boolean hasBall = false;
  private boolean beamDetected = false;
  private boolean ejectTimerRunning = false;

  public IntakeSubsystem(IntakeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);

    // Push tunable changes down to the hardware. Each runs once at startup, then on every edit.
    LoggedTunableNumber.ifChanged(
        hashCode(),
        values -> io.setPID(values[0], values[1], values[2], values[3]),
        IntakeConstants.kP,
        IntakeConstants.kD,
        IntakeConstants.kS,
        IntakeConstants.kV);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        values -> io.setCurrentLimits(values[0], values[1]),
        IntakeConstants.statorCurrentLimitAmps,
        IntakeConstants.supplyCurrentLimitAmps);

    beamDetected = beamDebouncer.calculate(inputs.beamBroken);

    // An eject that is running to completion must not resume by itself after a disable/enable.
    if (DriverStation.isDisabled()) {
      goal = Goal.IDLE;
      ejectTimerRunning = false;
    }

    double setpointRPM = 0.0;
    switch (goal) {
      case INTAKE -> {
        setpointRPM = IntakeConstants.intakeRPM.get();
        io.setVelocityRPM(setpointRPM);
        if (beamDetected) {
          hasBall = true;
          goal = Goal.IDLE;
          io.stop();
        }
      }
      case EJECT -> {
        setpointRPM = -IntakeConstants.ejectRPM.get();
        io.setVelocityRPM(setpointRPM);
        if (ejectTotalTimer.hasElapsed(IntakeConstants.ejectMaxSeconds.get())) {
          // Safety: the ball never cleared the beam (jam or stuck sensor). Give up and stop.
          goal = Goal.IDLE;
          ejectTimerRunning = false;
          io.stop();
        } else if (beamDetected) {
          // Ball still in the beam: keep pushing and restart the extra timer.
          ejectTimerRunning = false;
        } else {
          if (!ejectTimerRunning) {
            ejectTimer.restart();
            ejectTimerRunning = true;
          }
          if (ejectTimer.hasElapsed(IntakeConstants.ejectExtraSeconds.get())) {
            hasBall = false;
            goal = Goal.IDLE;
            ejectTimerRunning = false;
            io.stop();
          }
        }
      }
      case IDLE -> {
        io.stop();
        // With the motor stopped, the beam break is the source of truth. This also corrects the
        // state if a ball is removed or loaded by hand, or an attempt is cut short.
        hasBall = beamDetected;
      }
    }

    Logger.recordOutput("Intake/Goal", goal.name());
    Logger.recordOutput("Intake/HasBall", hasBall);
    Logger.recordOutput("Intake/BeamDetected", beamDetected);
    Logger.recordOutput("Intake/SetpointRPM", setpointRPM);
  }

  /**
   * Hold-to-run command. The direction is decided when the command starts: eject if a ball is held,
   * otherwise intake. Releasing the button stops an intake attempt, but an eject that has started
   * always runs until the ball is out.
   */
  public Command intakeOrEjectCommand() {
    return Commands.startEnd(this::startIntakeOrEject, this::stopRequest, this)
        .withName("IntakeOrEject");
  }

  private void startIntakeOrEject() {
    // An eject already in progress keeps running; pressing again does not restart or reverse it.
    if (goal == Goal.EJECT) {
      return;
    }
    ejectTimerRunning = false;
    goal = hasBall ? Goal.EJECT : Goal.INTAKE;
    if (goal == Goal.EJECT) {
      ejectTotalTimer.restart();
    }
  }

  private void stopRequest() {
    // Releasing the button cancels an intake attempt, but a started eject runs to completion.
    if (goal == Goal.INTAKE) {
      goal = Goal.IDLE;
    }
  }

  /** Whether the intake currently holds a ball. */
  public boolean hasBall() {
    return hasBall;
  }

  /** Trigger that is true while the intake holds a ball (handy for LEDs or rumble). */
  public Trigger hasBallTrigger() {
    return new Trigger(this::hasBall);
  }
}
