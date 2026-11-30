// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * Physics sim for the intake: a gravity-loaded {@link SingleJointedArmSim} for the pivot and a
 * {@link FlywheelSim} for the rollers, plus a faked beam break.
 *
 * <p>Gains note: the real Slot 1 uses PositionTorqueCurrentFOC, whose gains are in AMPS. This sim
 * drives the arm with voltage only, so it always uses the Slot 0 (voltage) gains. The subsystem
 * still logs which slot it asked for, so the handoff is visible in the demo even though the stiff
 * current response is not reproduced.
 */
public class IntakeIOSim implements IntakeIO {
  private static final double LOOP_PERIOD_SEC = 0.02;
  private static final double BATTERY_VOLTS = 12.0;
  private static final DCMotor PIVOT_GEARBOX = DCMotor.getKrakenX60Foc(1);
  private static final DCMotor ROLLER_GEARBOX = DCMotor.getKrakenX60Foc(1);

  private final SingleJointedArmSim pivotSim =
      new SingleJointedArmSim(
          PIVOT_GEARBOX,
          IntakeConstants.PIVOT_GEAR_RATIO,
          IntakeConstants.SIM_PIVOT_MOI_KG_M2,
          IntakeConstants.SIM_PIVOT_ARM_LENGTH_METERS,
          Units.degreesToRadians(IntakeConstants.PIVOT_MIN_ANGLE_DEG),
          Units.degreesToRadians(IntakeConstants.PIVOT_MAX_ANGLE_DEG),
          true, // simulate gravity
          Units.degreesToRadians(IntakeConstants.PIVOT_STOWED_ANGLE_DEG));

  private final FlywheelSim rollerSim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(
              ROLLER_GEARBOX,
              IntakeConstants.SIM_ROLLER_MOI_KG_M2,
              IntakeConstants.ROLLER_GEAR_RATIO),
          ROLLER_GEARBOX);

  /** Dashboard toggle to trip the beam break by hand during the demo. */
  private final LoggedNetworkBoolean forceBall =
      new LoggedNetworkBoolean("/SmartDashboard/Intake/SimForceBall", false);

  // Closed loops run in mechanism units (rotations, rot/s) so gains match the real robot.
  private final PIDController pivotController =
      new PIDController(
          IntakeConstants.PIVOT_SLOT0_KP,
          IntakeConstants.PIVOT_SLOT0_KI,
          IntakeConstants.PIVOT_SLOT0_KD);
  private final PIDController rollerController =
      new PIDController(
          IntakeConstants.ROLLER_KP, IntakeConstants.ROLLER_KI, IntakeConstants.ROLLER_KD);

  private double pivotKG = IntakeConstants.PIVOT_SLOT0_KG;
  private double rollerKS = IntakeConstants.ROLLER_KS;
  private double rollerKV = IntakeConstants.ROLLER_KV;

  private boolean pivotClosedLoop = false;
  private double pivotSetpointRotations = 0.0;
  private double pivotAppliedVolts = 0.0;

  private boolean rollerClosedLoop = false;
  private double rollerSetpointRps = 0.0;
  private double rollerAppliedVolts = 0.0;
  private double rollerPositionRotations = 0.0;

  private boolean simIntaking = false;
  private double simBallDelaySec = IntakeConstants.SIM_BALL_PICKUP_DELAY_SEC;
  private double intakingTimer = 0.0;
  private double ejectTimer = 0.0;
  private boolean ballLatched = false;

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    // ---------------- pivot ----------------
    if (pivotClosedLoop) {
      double measuredRotations = Units.radiansToRotations(pivotSim.getAngleRads());
      double gravityFeedforward = pivotKG * Math.cos(pivotSim.getAngleRads());
      pivotAppliedVolts =
          MathUtil.clamp(
              pivotController.calculate(measuredRotations, pivotSetpointRotations)
                  + gravityFeedforward,
              -BATTERY_VOLTS,
              BATTERY_VOLTS);
    }
    pivotSim.setInputVoltage(pivotAppliedVolts);
    pivotSim.update(LOOP_PERIOD_SEC);

    // ---------------- rollers ----------------
    if (rollerClosedLoop) {
      double measuredRps = rollerSim.getAngularVelocityRPM() / 60.0;
      double feedforward = rollerKS * Math.signum(rollerSetpointRps) + rollerKV * rollerSetpointRps;
      rollerAppliedVolts =
          MathUtil.clamp(
              rollerController.calculate(measuredRps, rollerSetpointRps) + feedforward,
              -BATTERY_VOLTS,
              BATTERY_VOLTS);
    }
    rollerSim.setInputVoltage(rollerAppliedVolts);
    rollerSim.update(LOOP_PERIOD_SEC);
    rollerPositionRotations += (rollerSim.getAngularVelocityRPM() / 60.0) * LOOP_PERIOD_SEC;

    updateFakeBall();

    inputs.rollerConnected = true;
    inputs.rollerVelocityRPM = rollerSim.getAngularVelocityRPM();
    inputs.rollerPositionRotations = rollerPositionRotations;
    inputs.rollerAppliedVolts = rollerAppliedVolts;
    inputs.rollerStatorCurrentAmps = Math.abs(rollerSim.getCurrentDrawAmps());
    inputs.rollerSupplyCurrentAmps = Math.abs(rollerSim.getCurrentDrawAmps());
    inputs.rollerTempCelsius = 25.0;

    inputs.pivotConnected = true;
    inputs.pivotVelocityRPM =
        Units.radiansPerSecondToRotationsPerMinute(pivotSim.getVelocityRadPerSec());
    inputs.pivotPositionRotations = Units.radiansToRotations(pivotSim.getAngleRads());
    inputs.pivotAngleDegrees = Units.radiansToDegrees(pivotSim.getAngleRads());
    inputs.pivotAppliedVolts = pivotAppliedVolts;
    inputs.pivotStatorCurrentAmps = Math.abs(pivotSim.getCurrentDrawAmps());
    inputs.pivotSupplyCurrentAmps = Math.abs(pivotSim.getCurrentDrawAmps());
    inputs.pivotTempCelsius = 25.0;

    inputs.beamBreakTripped = ballLatched || forceBall.get();
  }

  /**
   * Fakes the beam break: after {@code simBallDelaySec} of being in DEPLOYED_INTAKING, pretend the
   * football got sucked in. Running the rollers backwards drops it again.
   */
  private void updateFakeBall() {
    if (!ballLatched && simIntaking) {
      intakingTimer += LOOP_PERIOD_SEC;
      ejectTimer = 0.0;
      if (intakingTimer >= simBallDelaySec) {
        ballLatched = true;
        intakingTimer = 0.0;
      }
    } else if (ballLatched && rollerSim.getAngularVelocityRPM() < -200.0) {
      ejectTimer += LOOP_PERIOD_SEC;
      intakingTimer = 0.0;
      if (ejectTimer >= IntakeConstants.SIM_BALL_EJECT_SEC) {
        ballLatched = false;
        ejectTimer = 0.0;
      }
    } else {
      intakingTimer = 0.0;
      ejectTimer = 0.0;
    }
  }

  @Override
  public void setSimIntaking(boolean intaking) {
    simIntaking = intaking;
  }

  @Override
  public void setSimBallDelay(double seconds) {
    simBallDelaySec = seconds;
  }

  @Override
  public void setRollerVelocity(double rpm) {
    rollerClosedLoop = true;
    rollerSetpointRps = rpm / 60.0;
  }

  @Override
  public void setRollerVoltage(double volts) {
    rollerClosedLoop = false;
    rollerAppliedVolts = MathUtil.clamp(volts, -BATTERY_VOLTS, BATTERY_VOLTS);
  }

  @Override
  public void stopRollers() {
    rollerClosedLoop = false;
    rollerSetpointRps = 0.0;
    rollerAppliedVolts = 0.0;
  }

  @Override
  public void setPivotAngle(double degrees, boolean useStiffSlot) {
    // useStiffSlot intentionally unused; see the class javadoc.
    pivotClosedLoop = true;
    pivotSetpointRotations = degrees / 360.0;
  }

  @Override
  public void setPivotVoltage(double volts) {
    pivotClosedLoop = false;
    pivotAppliedVolts = MathUtil.clamp(volts, -BATTERY_VOLTS, BATTERY_VOLTS);
  }

  @Override
  public void stopPivot() {
    pivotClosedLoop = false;
    pivotAppliedVolts = 0.0;
  }

  @Override
  public void zeroPivot(double currentAngleDegrees) {
    pivotSim.setState(Units.degreesToRadians(currentAngleDegrees), 0.0);
  }

  @Override
  public void setRollerGains(double kP, double kI, double kD, double kS, double kV) {
    rollerController.setPID(kP, kI, kD);
    rollerKS = kS;
    rollerKV = kV;
  }

  @Override
  public void setPivotSlot0Gains(double kP, double kI, double kD, double kG) {
    pivotController.setPID(kP, kI, kD);
    pivotKG = kG;
  }
}
