package frc.robot.subsystems.intake;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

/**
 * Intake subsystem. Owns the state machine, jam detection and tunable numbers.
 *
 * <p>It never touches the motor directly; all hardware access goes through IntakeIO.
 */
public class IntakeSubsystem extends SubsystemBase {

  /** Every state the intake can be in. */
  public enum IntakeState {
    IDLE, // motor off, waiting for a button
    INTAKING, // X held: running forward
    UNJAMMING, // jam detected: running in reverse for a set time
    STOPPED_JAMMED, // jammed again right after unjamming: motor off until a new button press
    REVERSING // Y held: running in reverse
  }

  // ---------------- Hardware ----------------
  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

  // ---------------- Tunable numbers (live in Elastic under Intake/Tuning) ----------------
  private final LoggedTunableNumber kP = new LoggedTunableNumber("kP", IntakeConstants.DEFAULT_KP);
  private final LoggedTunableNumber kS = new LoggedTunableNumber("kS", IntakeConstants.DEFAULT_KS);
  private final LoggedTunableNumber kV = new LoggedTunableNumber("kV", IntakeConstants.DEFAULT_KV);
  private final LoggedTunableNumber forwardRPM =
      new LoggedTunableNumber("ForwardRPM", IntakeConstants.DEFAULT_FORWARD_RPM);
  private final LoggedTunableNumber reverseRPM =
      new LoggedTunableNumber("ReverseRPM", IntakeConstants.DEFAULT_REVERSE_RPM);
  private final LoggedTunableNumber jamCurrentAmps =
      new LoggedTunableNumber("JamCurrentAmps", IntakeConstants.DEFAULT_JAM_CURRENT_AMPS);
  private final LoggedTunableNumber jamRPM =
      new LoggedTunableNumber("JamRPM", IntakeConstants.DEFAULT_JAM_RPM);
  private final LoggedTunableNumber jamDebounceSec =
      new LoggedTunableNumber("JamDebounceSec", IntakeConstants.DEFAULT_JAM_DEBOUNCE_SEC);
  private final LoggedTunableNumber unjamTimeSec =
      new LoggedTunableNumber("UnjamTimeSec", IntakeConstants.DEFAULT_UNJAM_TIME_SEC);
  private final LoggedTunableNumber rejamWindowSec =
      new LoggedTunableNumber("RejamWindowSec", IntakeConstants.DEFAULT_REJAM_WINDOW_SEC);

  // ---------------- State machine ----------------
  private IntakeState state = IntakeState.IDLE;
  private final Timer stateTimer = new Timer(); // time spent in the current state
  private double lastUnjamFinishedTime = Double.NEGATIVE_INFINITY; // when UNJAMMING last ended

  // ---------------- Driver inputs ----------------
  private boolean forwardHeld = false;
  private boolean reverseHeld = false;
  private boolean lastForwardHeld = false; // used to find new presses
  private boolean lastReverseHeld = false;

  // ---------------- Jam detection ----------------
  private final Debouncer jamDebouncer =
      new Debouncer(IntakeConstants.DEFAULT_JAM_DEBOUNCE_SEC, Debouncer.DebounceType.kRising);
  private boolean jamDetected = false;
  private double targetRPM = 0.0;

  public IntakeSubsystem(IntakeIO io) {
    this.io = io;
    stateTimer.start();
  }

  // ============================================================
  // Public API used by button bindings
  // ============================================================

  /** Tell the subsystem whether the forward (X) button is held. */
  public void setForwardHeld(boolean held) {
    forwardHeld = held;
  }

  /** Tell the subsystem whether the reverse (Y) button is held. */
  public void setReverseHeld(boolean held) {
    reverseHeld = held;
  }

  /**
   * Command for whileTrue(): marks forward as held while running, released when it ends.
   *
   * <p>It intentionally does NOT require this subsystem. If it did, pressing Y would cancel the X
   * command and we could never tell that both buttons are held. The state machine in periodic() is
   * what actually drives the motor.
   */
  public Command forwardHeldCommand() {
    return Commands.startEnd(() -> setForwardHeld(true), () -> setForwardHeld(false))
        .withName("IntakeForwardHeld");
  }

  /** Command for whileTrue(): marks reverse as held while running, released when it ends. */
  public Command reverseHeldCommand() {
    return Commands.startEnd(() -> setReverseHeld(true), () -> setReverseHeld(false))
        .withName("IntakeReverseHeld");
  }

  public IntakeState getState() {
    return state;
  }

  // ============================================================
  // Main loop (runs every 20 ms)
  // ============================================================

  @Override
  public void periodic() {
    // 1. Read sensors and log them (shows up as Intake/VelocityRPM, Intake/StatorCurrentAmps, ...)
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);

    // 2. Push any changed gains to the motor controller
    updateGainsIfChanged();

    // 3. Check for a jam (only while running forward)
    jamDetected = checkForJam();

    // 4. Pick the next state, then drive the motor for that state
    if (DriverStation.isDisabled()) {
      setState(IntakeState.IDLE); // always start fresh after being disabled
    } else {
      updateStateMachine();
    }
    applyOutput();

    // 5. Remember button states so we can find new presses next loop
    lastForwardHeld = forwardHeld;
    lastReverseHeld = reverseHeld;

    // 6. Log everything else
    logOutputs();
  }

  // ============================================================
  // Helpers
  // ============================================================

  /** Applies new kP/kS/kV to the TalonFX as soon as any of them changes in Elastic. */
  private void updateGainsIfChanged() {
    // Call all three so each one updates its saved "last value"
    boolean kPChanged = kP.hasChanged();
    boolean kSChanged = kS.hasChanged();
    boolean kVChanged = kV.hasChanged();
    if (kPChanged || kSChanged || kVChanged) {
      io.setGains(kP.get(), kS.get(), kV.get());
    }
  }

  /** True when current is high AND speed is low for longer than the debounce time. */
  private boolean checkForJam() {
    jamDebouncer.setDebounceTime(jamDebounceSec.get());

    boolean jamCondition =
        state == IntakeState.INTAKING
            && inputs.statorCurrentAmps > jamCurrentAmps.get()
            && Math.abs(inputs.velocityRPM) < jamRPM.get();

    // The debouncer only returns true once jamCondition has been true long enough
    return jamDebouncer.calculate(jamCondition);
  }

  /** Decides which state to be in based on buttons, timers and jam detection. */
  private void updateStateMachine() {
    boolean bothHeld = forwardHeld && reverseHeld;
    boolean forwardPressed = forwardHeld && !lastForwardHeld; // new press this loop
    boolean reversePressed = reverseHeld && !lastReverseHeld;

    switch (state) {
      case IDLE:
        if (bothHeld) {
          break; // both buttons = stay stopped
        } else if (forwardHeld) {
          setState(IntakeState.INTAKING); // rule 1
        } else if (reverseHeld) {
          setState(IntakeState.REVERSING); // rule 2
        }
        break;

      case INTAKING:
        if (bothHeld || !forwardHeld) {
          setState(IntakeState.IDLE); // rule 3 (or both held = stop)
        } else if (jamDetected) {
          boolean justUnjammed =
              Timer.getFPGATimestamp() - lastUnjamFinishedTime <= rejamWindowSec.get();
          if (justUnjammed) {
            setState(IntakeState.STOPPED_JAMMED); // rule 8
          } else {
            setState(IntakeState.UNJAMMING); // rule 5
          }
        }
        break;

      case UNJAMMING:
        if (bothHeld) {
          setState(IntakeState.IDLE); // both held = stop
        } else if (reverseHeld) {
          setState(IntakeState.REVERSING); // rule 12: Y overrides the automatic unjam
        } else if (stateTimer.hasElapsed(unjamTimeSec.get())) {
          lastUnjamFinishedTime = Timer.getFPGATimestamp();
          if (forwardHeld) {
            setState(IntakeState.INTAKING); // rule 6
          } else {
            setState(IntakeState.IDLE); // rule 7
          }
        }
        break;

      case STOPPED_JAMMED:
        // Rule 9: stay off until a NEW press. Holding X from before does nothing.
        if (bothHeld) {
          break;
        } else if (forwardPressed) {
          setState(IntakeState.INTAKING); // rule 10
        } else if (reversePressed) {
          setState(IntakeState.REVERSING); // rule 11
        }
        break;

      case REVERSING:
        if (bothHeld || !reverseHeld) {
          setState(IntakeState.IDLE); // rule 4 (or both held = stop)
        }
        break;
    }
  }

  /** Changes state and restarts the state timer. */
  private void setState(IntakeState newState) {
    if (newState == state) {
      return;
    }
    // Only UNJAMMING -> INTAKING keeps the "just unjammed" time; any other change starts fresh
    if (newState != IntakeState.INTAKING) {
      lastUnjamFinishedTime = Double.NEGATIVE_INFINITY;
    }
    state = newState;
    stateTimer.restart();
  }

  /** Sends the right command to the motor for the current state. */
  private void applyOutput() {
    switch (state) {
      case INTAKING:
        targetRPM = forwardRPM.get();
        break;
      case UNJAMMING:
      case REVERSING:
        targetRPM = -reverseRPM.get(); // reverse RPM is stored as a positive number
        break;
      case IDLE:
      case STOPPED_JAMMED:
      default:
        targetRPM = 0.0;
        break;
    }

    if (targetRPM == 0.0) {
      io.stop(); // coast instead of holding 0 RPM with the PID
    } else {
      io.setVelocityRPM(targetRPM);
    }
  }

  /** Logs outputs so they show up in AdvantageScope and Elastic under Intake/. */
  private void logOutputs() {
    Logger.recordOutput("Intake/State", state);
    Logger.recordOutput("Intake/TargetRPM", targetRPM);
    Logger.recordOutput("Intake/JamDetected", jamDetected);
    Logger.recordOutput("Intake/ForwardHeld", forwardHeld);
    Logger.recordOutput("Intake/ReverseHeld", reverseHeld);

    // Current value of every tunable number
    Logger.recordOutput("Intake/Tuning/kP", kP.get());
    Logger.recordOutput("Intake/Tuning/kS", kS.get());
    Logger.recordOutput("Intake/Tuning/kV", kV.get());
    Logger.recordOutput("Intake/Tuning/ForwardRPM", forwardRPM.get());
    Logger.recordOutput("Intake/Tuning/ReverseRPM", reverseRPM.get());
    Logger.recordOutput("Intake/Tuning/JamCurrentAmps", jamCurrentAmps.get());
    Logger.recordOutput("Intake/Tuning/JamRPM", jamRPM.get());
    Logger.recordOutput("Intake/Tuning/JamDebounceSec", jamDebounceSec.get());
    Logger.recordOutput("Intake/Tuning/UnjamTimeSec", unjamTimeSec.get());
    Logger.recordOutput("Intake/Tuning/RejamWindowSec", rejamWindowSec.get());
  }
}
