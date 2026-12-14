// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

/**
 * Football intake: a single roller motor driving the roller hex shafts and, through belts at two
 * different ratios, the pair of guide plates that turn the ball.
 *
 * <p>The intake is <b>fixed to the frame</b> in the bottom position, so there is no pivot and no arm
 * motion. Every state differs only in what the rollers are doing.
 *
 * <p>State machine in the style of Team 341: commands only ever set {@link #wantedState}, and {@link
 * #periodic()} resolves that into {@link #currentState} and applies outputs. Nothing writes to the
 * motor outside of {@code periodic()}.
 *
 * <p>There is no ball sensor. The football is detected from the rollers themselves -- see {@link
 * #updateBallDetection(State)}.
 */
public class Intake extends SubsystemBase {

  /** Matches the robot loop period; the detection timers count loops, not wall clock. */
  private static final double LOOP_PERIOD_SEC = 0.02;

  /** Used for both the wanted and the current state. */
  public enum State {
    /** Rollers off. */
    IDLE,
    /** Rollers pulling in. */
    INTAKING,
    /** Ball captured: rollers at a small hold voltage. */
    HOLDING,
    /** Rollers reversed slowly to eject. */
    OUTTAKING
  }

  // ---- Mechanism2d colors ----
  private static final Color8Bit COLOR_IDLE = new Color8Bit(70, 70, 80);
  private static final Color8Bit COLOR_INTAKING = new Color8Bit(0, 220, 60);
  private static final Color8Bit COLOR_OUTTAKING = new Color8Bit(230, 40, 40);
  private static final Color8Bit COLOR_HOLDING = new Color8Bit(245, 215, 0);
  private static final Color8Bit COLOR_BALL = new Color8Bit(150, 80, 30);
  private static final Color8Bit COLOR_NO_BALL = new Color8Bit(25, 25, 30);

  // ------------------------- tunables -------------------------
  private static final LoggedTunableNumber rollerIntakeRPM =
      new LoggedTunableNumber("Intake/RollerIntakeRPM", IntakeConstants.ROLLER_INTAKE_RPM);
  private static final LoggedTunableNumber rollerOuttakeRPM =
      new LoggedTunableNumber("Intake/RollerOuttakeRPM", IntakeConstants.ROLLER_OUTTAKE_RPM);
  private static final LoggedTunableNumber rollerHoldVolts =
      new LoggedTunableNumber("Intake/RollerHoldVolts", IntakeConstants.ROLLER_HOLD_VOLTS);

  // Roller velocity, Slot 0. kV especially: it sets how much of the job the feedforward does, and
  // therefore where the ball-detection voltage threshold has to sit.
  private static final LoggedTunableNumber rollerKP =
      new LoggedTunableNumber("Intake/Roller_kP", IntakeConstants.ROLLER_KP);
  private static final LoggedTunableNumber rollerKI =
      new LoggedTunableNumber("Intake/Roller_kI", IntakeConstants.ROLLER_KI);
  private static final LoggedTunableNumber rollerKD =
      new LoggedTunableNumber("Intake/Roller_kD", IntakeConstants.ROLLER_KD);
  private static final LoggedTunableNumber rollerKS =
      new LoggedTunableNumber("Intake/Roller_kS", IntakeConstants.ROLLER_KS);
  private static final LoggedTunableNumber rollerKV =
      new LoggedTunableNumber("Intake/Roller_kV", IntakeConstants.ROLLER_KV);

  // ---- Sensorless ball detection. All four are live-editable from Elastic while testing. ----
  private static final LoggedTunableNumber ballDetectRpmThreshold =
      new LoggedTunableNumber(
          "Intake/BallDetectRpmThreshold", IntakeConstants.BALL_DETECT_RPM_THRESHOLD);
  private static final LoggedTunableNumber ballDetectVoltsThreshold =
      new LoggedTunableNumber(
          "Intake/BallDetectVoltsThreshold", IntakeConstants.BALL_DETECT_VOLTS_THRESHOLD);
  private static final LoggedTunableNumber ballDetectStartupDelaySec =
      new LoggedTunableNumber(
          "Intake/BallDetectStartupDelaySec", IntakeConstants.BALL_DETECT_STARTUP_DELAY_SEC);
  private static final LoggedTunableNumber ballDetectDebounceSec =
      new LoggedTunableNumber(
          "Intake/BallDetectDebounceSec", IntakeConstants.BALL_DETECT_DEBOUNCE_SEC);

  // ------------------------- state -------------------------
  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

  private State wantedState = State.IDLE;
  private State currentState = State.IDLE;

  /** Latched: the stall signature disappears the moment we stop intaking, the ball does not. */
  private boolean ballDetected = false;

  private double rollerRunSeconds = 0.0;
  private double detectSeconds = 0.0;
  private boolean detectSignature = false;
  private double detectRpm = 0.0;
  private double detectVolts = 0.0;

  /** Sim only: forwarded to the IO in {@code periodic()} like every other IO write. */
  private boolean simBallLoadRequested = false;

  // ------------------------- Mechanism2d -------------------------
  // Nothing moves on this mechanism now that the intake is frame-fixed, so the two ligaments are
  // state indicators rather than a kinematic picture: a vertical bar coloured by roller state and a
  // horizontal bar that fills in when a ball is on board.
  private final Mechanism2d mechanism = new Mechanism2d(1.0, 0.6);
  private final MechanismRoot2d root = mechanism.getRoot("IntakeRoot", 0.5, 0.15);
  private final MechanismLigament2d rollerLigament;
  private final MechanismLigament2d ballLigament;

  public Intake(IntakeIO io) {
    this.io = io;

    rollerLigament = root.append(new MechanismLigament2d("Rollers", 0.25, 90, 22, COLOR_IDLE));
    ballLigament = root.append(new MechanismLigament2d("Ball", 0.18, 0, 26, COLOR_NO_BALL));

    SmartDashboard.putData("Intake/Mechanism", mechanism);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);

    // Deliberately before handleStateTransitions(): currentState is still last loop's value, and
    // the inputs just read are the result of last loop's outputs, so the two line up.
    updateBallDetection(currentState);

    pushTunables();
    currentState = handleStateTransitions();
    applyState(currentState);

    // Sim-only football drag. No-op on real hardware.
    io.setSimBallLoad(simBallLoadRequested);

    updateMechanism2d();

    Logger.recordOutput("Intake/WantedState", wantedState.toString());
    Logger.recordOutput("Intake/CurrentState", currentState.toString());
    Logger.recordOutput("Intake/BallDetected", ballDetected);
    Logger.recordOutput("Intake/BallDetect/RollerRPM", detectRpm);
    Logger.recordOutput("Intake/BallDetect/RollerVolts", detectVolts);
    Logger.recordOutput("Intake/BallDetect/RpmThreshold", ballDetectRpmThreshold.get());
    Logger.recordOutput("Intake/BallDetect/VoltsThreshold", ballDetectVoltsThreshold.get());
    Logger.recordOutput("Intake/BallDetect/SignaturePresent", detectSignature);
    Logger.recordOutput("Intake/BallDetect/RollerRunSeconds", rollerRunSeconds);
    Logger.recordOutput("Intake/BallDetect/DetectSeconds", detectSeconds);
    Logger.recordOutput("Intake/Rollers/FastPlateRPM", getFastPlateRPM());
    Logger.recordOutput("Intake/Rollers/SlowPlateRPM", getSlowPlateRPM());
  }

  /**
   * Sensorless football detection, replacing the beam break we do not have.
   *
   * <p>A ball in the rollers is a torque load. It drags the roller shaft below its velocity
   * setpoint, and the Slot 0 velocity PID answers by raising its output voltage. So a captured ball
   * reads as <b>low RPM and high applied voltage at the same time</b>.
   *
   * <p>Neither half works alone, and the AND is not enough either: roller spin-up is also low RPM at
   * high voltage, which is exactly the false positive {@code startupDelay} exists to mask. The
   * debounce then rejects momentary dips from a ball bouncing off the plates without being captured.
   *
   * <p>The result is <b>latched</b>. Once HOLDING drops the rollers to the gentle hold voltage the
   * stall signature is gone, but the ball is not, so the latch is only cleared by an explicit
   * OUTTAKING or IDLE request in {@link #handleStateTransitions()}.
   *
   * @param activeState the state whose outputs produced the readings now in {@code inputs}
   */
  private void updateBallDetection(State activeState) {
    // Magnitudes, so an inverted roller cannot silently disable detection.
    detectRpm = Math.abs(inputs.rollerVelocityRPM);
    detectVolts = Math.abs(inputs.rollerAppliedVolts);

    if (activeState != State.INTAKING) {
      rollerRunSeconds = 0.0;
      detectSeconds = 0.0;
      detectSignature = false;
      return;
    }

    rollerRunSeconds += LOOP_PERIOD_SEC;
    detectSignature =
        rollerRunSeconds >= ballDetectStartupDelaySec.get()
            && detectRpm < ballDetectRpmThreshold.get()
            && detectVolts > ballDetectVoltsThreshold.get();

    if (!detectSignature) {
      detectSeconds = 0.0;
      return;
    }
    detectSeconds += LOOP_PERIOD_SEC;
    if (detectSeconds >= ballDetectDebounceSec.get()) {
      ballDetected = true;
    }
  }

  /** Resolves wantedState into the state we actually run this loop. */
  private State handleStateTransitions() {
    switch (wantedState) {
      case INTAKING:
        // The ball arriving is what ends intaking, so latch into HOLDING.
        if (ballDetected) {
          wantedState = State.HOLDING;
          return State.HOLDING;
        }
        return State.INTAKING;

      case OUTTAKING:
        // Spitting it out: whatever we were holding is on its way out, so drop the latch.
        ballDetected = false;
        return State.OUTTAKING;

      case HOLDING:
        return State.HOLDING;

      case IDLE:
      default:
        // Either nothing was captured, or the driver is declaring the intake empty.
        ballDetected = false;
        return State.IDLE;
    }
  }

  private void applyState(State state) {
    switch (state) {
      case INTAKING:
        io.setRollerVelocity(rollerIntakeRPM.get());
        break;

      case HOLDING:
        double holdVolts = rollerHoldVolts.get();
        if (Math.abs(holdVolts) < 0.01) {
          io.stopRollers();
        } else {
          io.setRollerVoltage(holdVolts);
        }
        break;

      case OUTTAKING:
        io.setRollerVelocity(-Math.abs(rollerOuttakeRPM.get()));
        break;

      case IDLE:
      default:
        io.stopRollers();
        break;
    }
  }

  private void updateMechanism2d() {
    Color8Bit rollerColor;
    switch (currentState) {
      case INTAKING:
        rollerColor = COLOR_INTAKING;
        break;
      case OUTTAKING:
        rollerColor = COLOR_OUTTAKING;
        break;
      case HOLDING:
        rollerColor = COLOR_HOLDING;
        break;
      default:
        rollerColor = ballDetected ? COLOR_HOLDING : COLOR_IDLE;
        break;
    }
    rollerLigament.setColor(rollerColor);
    ballLigament.setColor(ballDetected ? COLOR_BALL : COLOR_NO_BALL);
  }

  /** Pushes any changed tunable straight to the IO layer, no restart needed. */
  private void pushTunables() {
    LoggedTunableNumber.ifChanged(
        hashCode(),
        v -> io.setRollerGains(v[0], v[1], v[2], v[3], v[4]),
        rollerKP,
        rollerKI,
        rollerKD,
        rollerKS,
        rollerKV);
    // The setpoint and ball-detection tunables are read straight out of periodic(), so there is
    // nothing to push for those.
  }

  // ------------------------- public API -------------------------

  public void setWantedState(State state) {
    wantedState = state;
  }

  /** Sim only: hold a football against the rollers. No-op on real hardware. */
  public void setSimBallLoad(boolean loaded) {
    simBallLoadRequested = loaded;
  }

  public State getCurrentState() {
    return currentState;
  }

  public boolean hasBall() {
    return ballDetected;
  }

  public double getFastPlateRPM() {
    return inputs.rollerVelocityRPM / IntakeConstants.PLATE_FAST_PULLEY_RATIO;
  }

  public double getSlowPlateRPM() {
    return inputs.rollerVelocityRPM / IntakeConstants.PLATE_SLOW_PULLEY_RATIO;
  }

  // ------------------------- commands -------------------------

  /** Hold: run the rollers in. Release: hold the ball if we got one, else go idle. */
  public Command intakeCommand() {
    return startEnd(
            () -> setWantedState(State.INTAKING),
            () -> setWantedState(hasBall() ? State.HOLDING : State.IDLE))
        .withName("Intake");
  }

  /**
   * Toggle form, for a single press-on/press-off button.
   *
   * <p>Ends on its own as soon as the ball is detected, which is what lets one button do both jobs:
   * a second press cancels it (ending with no ball, so it goes idle), while a capture finishes it
   * normally (ending with a ball, so it holds).
   *
   * <p>Note that pressing this while already HOLDING a ball does nothing useful: the state machine
   * sees the latch and returns to HOLDING immediately, so the command ends on its first loop.
   * Outtake first to clear the latch.
   */
  public Command intakeToggleCommand() {
    return intakeCommand().until(this::hasBall).withName("IntakeToggle");
  }

  /** Hold: reverse the rollers slowly to eject. Release: go idle. */
  public Command outtakeCommand() {
    return startEnd(() -> setWantedState(State.OUTTAKING), () -> setWantedState(State.IDLE))
        .withName("Outtake");
  }

  public Command idleCommand() {
    return runOnce(() -> setWantedState(State.IDLE)).withName("Idle");
  }
}
