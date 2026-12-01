// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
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
 * Football intake: one roller motor (rollers + both guide plates on belts) and one pivot motor.
 *
 * <p>State machine in the style of Team 341: commands only ever set {@link #wantedState}, and
 * {@link #periodic()} resolves that into {@link #currentState} and applies outputs. Nothing writes
 * to the motors outside of {@code periodic()}.
 *
 * <p>There is no ball sensor. The football is detected from the rollers themselves -- see {@link
 * #updateBallDetection(State)}.
 */
public class Intake extends SubsystemBase {

  /** Matches the robot loop period; the detection timers count loops, not wall clock. */
  private static final double LOOP_PERIOD_SEC = 0.02;

  /** Used for both the wanted and the current state. */
  public enum State {
    /** Arm up, rollers off. */
    STOWED,
    /** Arm down, rollers pulling in. */
    DEPLOYED_INTAKING,
    /** Ball captured: arm stowed, rollers at a small hold voltage. */
    HOLDING,
    /** Arm down, rollers reversed to eject. */
    OUTTAKING
  }

  // ---- Mechanism2d colors ----
  private static final Color8Bit COLOR_ARM = new Color8Bit(140, 140, 150);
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
  private static final LoggedTunableNumber deployedAngleDeg =
      new LoggedTunableNumber("Intake/DeployedAngleDeg", IntakeConstants.PIVOT_DEPLOYED_ANGLE_DEG);
  private static final LoggedTunableNumber stowedAngleDeg =
      new LoggedTunableNumber("Intake/StowedAngleDeg", IntakeConstants.PIVOT_STOWED_ANGLE_DEG);

  // Pivot Slot 0: gentle PositionVoltage. Gains are VOLTS per mechanism rotation of error.
  private static final LoggedTunableNumber slot0KP =
      new LoggedTunableNumber("Intake/PivotSlot0_kP", IntakeConstants.PIVOT_SLOT0_KP);
  private static final LoggedTunableNumber slot0KI =
      new LoggedTunableNumber("Intake/PivotSlot0_kI", IntakeConstants.PIVOT_SLOT0_KI);
  private static final LoggedTunableNumber slot0KD =
      new LoggedTunableNumber("Intake/PivotSlot0_kD", IntakeConstants.PIVOT_SLOT0_KD);
  private static final LoggedTunableNumber slot0KG =
      new LoggedTunableNumber("Intake/PivotSlot0_kG", IntakeConstants.PIVOT_SLOT0_KG);

  // Pivot Slot 1: stiff PositionTorqueCurrentFOC. Gains are AMPS per mechanism rotation of error.
  private static final LoggedTunableNumber slot1KP =
      new LoggedTunableNumber("Intake/PivotSlot1_kP", IntakeConstants.PIVOT_SLOT1_KP);
  private static final LoggedTunableNumber slot1KI =
      new LoggedTunableNumber("Intake/PivotSlot1_kI", IntakeConstants.PIVOT_SLOT1_KI);
  private static final LoggedTunableNumber slot1KD =
      new LoggedTunableNumber("Intake/PivotSlot1_kD", IntakeConstants.PIVOT_SLOT1_KD);
  private static final LoggedTunableNumber slot1KG =
      new LoggedTunableNumber("Intake/PivotSlot1_kG", IntakeConstants.PIVOT_SLOT1_KG);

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

  private State wantedState = State.STOWED;
  private State currentState = State.STOWED;

  /** Latched: the stall signature disappears the moment we stop intaking, the ball does not. */
  private boolean ballDetected = false;

  private double rollerRunSeconds = 0.0;
  private double detectSeconds = 0.0;
  private boolean detectSignature = false;
  private double detectRpm = 0.0;
  private double detectVolts = 0.0;

  /** Sim only: forwarded to the IO in {@code periodic()} like every other IO write. */
  private boolean simBallLoadRequested = false;

  private double pivotTargetDeg = IntakeConstants.PIVOT_STOWED_ANGLE_DEG;
  private boolean usingStiffSlot = false;

  // ------------------------- Mechanism2d -------------------------
  private final Mechanism2d mechanism = new Mechanism2d(1.6, 1.0);
  private final MechanismRoot2d pivotRoot = mechanism.getRoot("PivotRoot", 0.85, 0.25);
  private final MechanismLigament2d armLigament;
  private final MechanismLigament2d rollerLigament;
  private final MechanismLigament2d ballLigament;

  public Intake(IntakeIO io) {
    this.io = io;

    armLigament =
        pivotRoot.append(
            new MechanismLigament2d(
                "Arm", 0.45, IntakeConstants.PIVOT_STOWED_ANGLE_DEG, 10, COLOR_ARM));
    // Child ligament angles are relative to the parent, so these ride along with the arm.
    rollerLigament =
        armLigament.append(new MechanismLigament2d("Roller", 0.14, -90, 22, COLOR_IDLE));
    ballLigament = armLigament.append(new MechanismLigament2d("Ball", 0.10, 90, 26, COLOR_NO_BALL));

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
    Logger.recordOutput("Intake/Pivot/AngleDegrees", inputs.pivotAngleDegrees);
    Logger.recordOutput("Intake/Pivot/TargetDegrees", pivotTargetDeg);
    Logger.recordOutput("Intake/Pivot/ErrorDegrees", pivotTargetDeg - inputs.pivotAngleDegrees);
    Logger.recordOutput("Intake/Pivot/UsingStiffSlot", usingStiffSlot);
    Logger.recordOutput("Intake/Pivot/AtTarget", atPivotTarget());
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
   * OUTTAKING or STOWED request in {@link #handleStateTransitions()}.
   *
   * @param activeState the state whose outputs produced the readings now in {@code inputs}
   */
  private void updateBallDetection(State activeState) {
    // Magnitudes, so an inverted roller cannot silently disable detection.
    detectRpm = Math.abs(inputs.rollerVelocityRPM);
    detectVolts = Math.abs(inputs.rollerAppliedVolts);

    if (activeState != State.DEPLOYED_INTAKING) {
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
      case DEPLOYED_INTAKING:
        // The ball arriving is what ends intaking, so latch into HOLDING.
        if (ballDetected) {
          wantedState = State.HOLDING;
          return State.HOLDING;
        }
        return State.DEPLOYED_INTAKING;

      case OUTTAKING:
        // Spitting it out: whatever we were holding is on its way out, so drop the latch.
        ballDetected = false;
        return State.OUTTAKING;

      case HOLDING:
        return State.HOLDING;

      case STOWED:
      default:
        // Either nothing was captured, or the driver is declaring the intake empty.
        ballDetected = false;
        return State.STOWED;
    }
  }

  private void applyState(State state) {
    switch (state) {
      case DEPLOYED_INTAKING:
        commandPivotTo(deployedAngleDeg.get());
        io.setRollerVelocity(rollerIntakeRPM.get());
        break;

      case HOLDING:
        commandPivotTo(stowedAngleDeg.get());
        double holdVolts = rollerHoldVolts.get();
        if (Math.abs(holdVolts) < 0.01) {
          io.stopRollers();
        } else {
          io.setRollerVoltage(holdVolts);
        }
        break;

      case OUTTAKING:
        commandPivotTo(deployedAngleDeg.get());
        io.setRollerVelocity(-Math.abs(rollerOuttakeRPM.get()));
        break;

      case STOWED:
      default:
        commandPivotTo(stowedAngleDeg.get());
        io.stopRollers();
        break;
    }
  }

  /**
   * 341's two-slot handoff: drive with the gentle voltage slot while the arm is far away, then swap
   * to the stiff torque-current slot for the last stretch so it settles hard and holds.
   */
  private void commandPivotTo(double degrees) {
    pivotTargetDeg =
        MathUtil.clamp(
            degrees, IntakeConstants.PIVOT_MIN_ANGLE_DEG, IntakeConstants.PIVOT_MAX_ANGLE_DEG);
    usingStiffSlot =
        Math.abs(pivotTargetDeg - inputs.pivotAngleDegrees)
            <= IntakeConstants.PIVOT_STIFF_SLOT_THRESHOLD_DEG;
    io.setPivotAngle(pivotTargetDeg, usingStiffSlot);
  }

  private void updateMechanism2d() {
    armLigament.setAngle(inputs.pivotAngleDegrees);

    Color8Bit rollerColor;
    switch (currentState) {
      case DEPLOYED_INTAKING:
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
    LoggedTunableNumber.ifChanged(
        hashCode(),
        v -> io.setPivotSlot0Gains(v[0], v[1], v[2], v[3]),
        slot0KP,
        slot0KI,
        slot0KD,
        slot0KG);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        v -> io.setPivotSlot1Gains(v[0], v[1], v[2], v[3]),
        slot1KP,
        slot1KI,
        slot1KD,
        slot1KG);
    // The ball-detection tunables are read straight out of periodic(), so there is nothing to push.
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

  public double getPivotAngleDegrees() {
    return inputs.pivotAngleDegrees;
  }

  public boolean atPivotTarget() {
    return Math.abs(pivotTargetDeg - inputs.pivotAngleDegrees)
        <= IntakeConstants.PIVOT_TOLERANCE_DEG;
  }

  public double getFastPlateRPM() {
    return inputs.rollerVelocityRPM / IntakeConstants.PLATE_FAST_PULLEY_RATIO;
  }

  public double getSlowPlateRPM() {
    return inputs.rollerVelocityRPM / IntakeConstants.PLATE_SLOW_PULLEY_RATIO;
  }

  // ------------------------- commands -------------------------

  /** Hold: deploy and intake. Release: hold the ball if we got one, else stow. */
  public Command deployAndIntakeCommand() {
    return startEnd(
            () -> setWantedState(State.DEPLOYED_INTAKING),
            () -> setWantedState(hasBall() ? State.HOLDING : State.STOWED))
        .withName("DeployAndIntake");
  }

  /**
   * Toggle form, for a single press-on/press-off button.
   *
   * <p>Ends on its own as soon as the ball is detected, which is what lets one button do both jobs:
   * a second press cancels it (ending with no ball, so it stows), while a capture finishes it
   * normally (ending with a ball, so it holds). Either way the end action runs, so the arm comes up
   * both times.
   *
   * <p>Note that pressing this while already HOLDING a ball does nothing useful: the state machine
   * sees the latch and returns to HOLDING immediately, so the command ends on its first loop.
   * Outtake first to clear the latch.
   */
  public Command intakeToggleCommand() {
    return deployAndIntakeCommand().until(this::hasBall).withName("IntakeToggle");
  }

  /** Hold: deploy and eject. Release: stow. */
  public Command outtakeCommand() {
    return startEnd(() -> setWantedState(State.OUTTAKING), () -> setWantedState(State.STOWED))
        .withName("Outtake");
  }

  public Command stowCommand() {
    return runOnce(() -> setWantedState(State.STOWED)).withName("Stow");
  }

  /**
   * Re-zero the pivot, declaring the arm to be on the stow hard stop. Push the arm against that
   * stop by hand first. Runs while disabled so you can do it in the pit.
   */
  public Command zeroPivotCommand() {
    return runOnce(() -> io.zeroPivot(stowedAngleDeg.get()))
        .ignoringDisable(true)
        .withName("ZeroPivot");
  }
}
