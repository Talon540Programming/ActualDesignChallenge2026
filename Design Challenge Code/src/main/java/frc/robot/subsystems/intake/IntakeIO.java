// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware abstraction for the intake. AdvantageKit's {@code @AutoLog} generates {@code
 * IntakeIOInputsAutoLogged} from the inputs class below; that is what {@link Intake} holds.
 *
 * <p>One motor only: the intake is frame-fixed, so there is no pivot.
 */
public interface IntakeIO {

  /** Everything we read FROM the hardware, once per loop. */
  @AutoLog
  public static class IntakeIOInputs {
    // ---- Roller motor: roller hex shafts + both guide plates (belted off one shaft) ----
    public boolean rollerConnected = false;
    public double rollerVelocityRPM = 0.0;
    public double rollerPositionRotations = 0.0;
    public double rollerAppliedVolts = 0.0;
    public double rollerStatorCurrentAmps = 0.0;
    public double rollerSupplyCurrentAmps = 0.0;
    public double rollerTempCelsius = 0.0;
  }

  /** Read all hardware into {@code inputs}. Called first thing every loop. */
  default void updateInputs(IntakeIOInputs inputs) {}

  // ---------------- rollers ----------------

  /** Closed-loop roller velocity in roller-shaft RPM. Positive pulls a ball IN. */
  default void setRollerVelocity(double rpm) {}

  /** Open-loop roller voltage, for the gentle hold on a captured ball. */
  default void setRollerVoltage(double volts) {}

  default void stopRollers() {}

  // ------------- live gain updates from LoggedTunableNumber -------------

  default void setRollerGains(double kP, double kI, double kD, double kS, double kV) {}

  // ------------- simulation hooks (no-ops on real hardware) -------------

  /**
   * Sim only: puts a football's worth of drag on the rollers, so the RPM really sags and the
   * velocity loop really pushes more voltage. The detection itself is never faked -- the subsystem
   * runs the same code it runs on the real robot.
   */
  default void setSimBallLoad(boolean loaded) {}
}
