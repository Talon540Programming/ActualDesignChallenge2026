// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

/**
 * Physics sim for the intake: a {@link FlywheelSim} for the rollers, plus an optional football-sized
 * drag load.
 *
 * <p>The intake is frame-fixed, so there is nothing else to simulate -- no arm, no gravity.
 *
 * <p>The ball load is modelled as an opposing voltage rather than a torque, because for a DC motor
 * the two are equivalent and the voltage form drops straight into {@code setInputVoltage}. What
 * matters is that {@code rollerAppliedVolts} still reports what the velocity loop <i>commanded</i>,
 * while the sim motor only receives the reduced voltage. That is what makes the measured RPM sag and
 * the commanded voltage climb -- exactly the signature {@link Intake} looks for, produced by real
 * simulated physics instead of a faked flag.
 */
public class IntakeIOSim implements IntakeIO {
  private static final double LOOP_PERIOD_SEC = 0.02;
  private static final double BATTERY_VOLTS = 12.0;
  private static final DCMotor ROLLER_GEARBOX = DCMotor.getKrakenX60Foc(1);

  private final FlywheelSim rollerSim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(
              ROLLER_GEARBOX,
              IntakeConstants.SIM_ROLLER_MOI_KG_M2,
              IntakeConstants.ROLLER_GEAR_RATIO),
          ROLLER_GEARBOX);

  // The closed loop runs in mechanism units (roller rot/s) so gains match the real robot.
  private final PIDController rollerController =
      new PIDController(
          IntakeConstants.ROLLER_KP, IntakeConstants.ROLLER_KI, IntakeConstants.ROLLER_KD);

  private double rollerKS = IntakeConstants.ROLLER_KS;
  private double rollerKV = IntakeConstants.ROLLER_KV;

  private boolean rollerClosedLoop = false;
  private double rollerSetpointRps = 0.0;
  private double rollerAppliedVolts = 0.0;
  private double rollerPositionRotations = 0.0;

  private boolean simBallLoad = false;

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    if (rollerClosedLoop) {
      double measuredRps = rollerSim.getAngularVelocityRPM() / 60.0;
      double feedforward = rollerKS * Math.signum(rollerSetpointRps) + rollerKV * rollerSetpointRps;
      rollerAppliedVolts =
          MathUtil.clamp(
              rollerController.calculate(measuredRps, rollerSetpointRps) + feedforward,
              -BATTERY_VOLTS,
              BATTERY_VOLTS);
    }

    // Capped at the drive voltage and always opposing it, so the football can only ever slow the
    // rollers -- never drag them backwards, which no amount of friction can do.
    double load =
        simBallLoad
            ? Math.min(IntakeConstants.SIM_BALL_LOAD_VOLTS, Math.abs(rollerAppliedVolts))
            : 0.0;
    double rollerSimVolts = rollerAppliedVolts - Math.signum(rollerAppliedVolts) * load;

    rollerSim.setInputVoltage(rollerSimVolts);
    rollerSim.update(LOOP_PERIOD_SEC);
    rollerPositionRotations += (rollerSim.getAngularVelocityRPM() / 60.0) * LOOP_PERIOD_SEC;

    inputs.rollerConnected = true;
    inputs.rollerVelocityRPM = rollerSim.getAngularVelocityRPM();
    inputs.rollerPositionRotations = rollerPositionRotations;
    inputs.rollerAppliedVolts = rollerAppliedVolts;
    inputs.rollerStatorCurrentAmps = Math.abs(rollerSim.getCurrentDrawAmps());
    inputs.rollerSupplyCurrentAmps = Math.abs(rollerSim.getCurrentDrawAmps());
    inputs.rollerTempCelsius = 25.0;
  }

  @Override
  public void setSimBallLoad(boolean loaded) {
    simBallLoad = loaded;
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
  public void setRollerGains(double kP, double kI, double kD, double kS, double kV) {
    rollerController.setPID(kP, kI, kD);
    rollerKS = kS;
    rollerKV = kV;
  }
}
