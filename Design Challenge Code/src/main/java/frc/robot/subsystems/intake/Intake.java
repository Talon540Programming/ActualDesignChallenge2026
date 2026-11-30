// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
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
 */
public class Intake extends SubsystemBase {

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

  private static final LoggedTunableNumber slot0KP =
      new LoggedTunableNumber("Intake/PivotSlot0_kP", IntakeConstants.PIVOT_SLOT0_KP);
  private static final LoggedTunableNumber slot0KD =
      new LoggedTunableNumber("Intake/PivotSlot0_kD", IntakeConstants.PIVOT_SLOT0_KD);
  private static final LoggedTunableNumber slot1KP =
      new LoggedTunableNumber("Intake/PivotSlot1_kP", IntakeConstants.PIVOT_SLOT1_KP);
  private static final LoggedTunableNumber slot1KD =
      new LoggedTunableNumber("Intake/PivotSlot1_kD", IntakeConstants.PIVOT_SLOT1_KD);

  // Added beyond the requested list: the sim roller loop needs these to look right on screen.
  private static final LoggedTunableNumber rollerKP =
      new LoggedTunableNumber("Intake/Roller_kP", IntakeConstants.ROLLER_KP);
  private static final LoggedTunableNumber rollerKD =
      new LoggedTunableNumber("Intake/Roller_kD", IntakeConstants.ROLLER_KD);

  /** Sim only: how long intaking runs before the fake beam break trips. */
  private static final LoggedTunableNumber simBallDelaySec =
      new LoggedTunableNumber("Intake/SimBallDelaySec", IntakeConstants.SIM_BALL_PICKUP_DELAY_SEC);

  // ------------------------- state -------------------------
  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

  private State wantedState = State.STOWED;
  private State currentState = State.STOWED;

  private final Debouncer beamBreakDebouncer =
      new Debouncer(IntakeConstants.BEAM_BREAK_DEBOUNCE_SEC, Debouncer.DebounceType.kBoth);
  private boolean ballDetected = false;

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

    ballDetected = beamBreakDebouncer.calculate(inputs.beamBreakTripped);

    pushTunables();
    currentState = handleStateTransitions();
    applyState(currentState);

    // Lets IntakeIOSim fake the ball arriving. No-op on real hardware.
    io.setSimIntaking(currentState == State.DEPLOYED_INTAKING);

    updateMechanism2d();

    Logger.recordOutput("Intake/WantedState", wantedState.toString());
    Logger.recordOutput("Intake/CurrentState", currentState.toString());
    Logger.recordOutput("Intake/HasBall", ballDetected);
    Logger.recordOutput("Intake/BeamBreakTripped", inputs.beamBreakTripped);
    Logger.recordOutput("Intake/Pivot/AngleDegrees", inputs.pivotAngleDegrees);
    Logger.recordOutput("Intake/Pivot/TargetDegrees", pivotTargetDeg);
    Logger.recordOutput("Intake/Pivot/ErrorDegrees", pivotTargetDeg - inputs.pivotAngleDegrees);
    Logger.recordOutput("Intake/Pivot/UsingStiffSlot", usingStiffSlot);
    Logger.recordOutput("Intake/Pivot/AtTarget", atPivotTarget());
    Logger.recordOutput("Intake/Rollers/FastPlateRPM", getFastPlateRPM());
    Logger.recordOutput("Intake/Rollers/SlowPlateRPM", getSlowPlateRPM());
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
        return State.OUTTAKING;

      case HOLDING:
        return State.HOLDING;

      case STOWED:
      default:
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
        v ->
            io.setRollerGains(
                v[0],
                IntakeConstants.ROLLER_KI,
                v[1],
                IntakeConstants.ROLLER_KS,
                IntakeConstants.ROLLER_KV),
        rollerKP,
        rollerKD);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        v ->
            io.setPivotSlot0Gains(
                v[0], IntakeConstants.PIVOT_SLOT0_KI, v[1], IntakeConstants.PIVOT_SLOT0_KG),
        slot0KP,
        slot0KD);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        v ->
            io.setPivotSlot1Gains(
                v[0], IntakeConstants.PIVOT_SLOT1_KI, v[1], IntakeConstants.PIVOT_SLOT1_KG),
        slot1KP,
        slot1KD);
    LoggedTunableNumber.ifChanged(hashCode(), v -> io.setSimBallDelay(v[0]), simBallDelaySec);
  }

  // ------------------------- public API -------------------------

  public void setWantedState(State state) {
    wantedState = state;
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
