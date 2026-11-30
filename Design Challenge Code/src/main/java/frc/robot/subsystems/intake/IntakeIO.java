// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware abstraction for the intake. AdvantageKit's {@code @AutoLog} generates {@code
 * IntakeIOInputsAutoLogged} from the inputs class below; that is what {@link Intake} holds.
 */
public interface IntakeIO {

  /** Everything we read FROM the hardware, once per loop. */
  @AutoLog
  public static class IntakeIOInputs {
    // ---- Motor 1: rollers + both guide plates (belted off one shaft) ----
    public boolean rollerConnected = false;
    public double rollerVelocityRPM = 0.0;
    public double rollerPositionRotations = 0.0;
    public double rollerAppliedVolts = 0.0;
    public double rollerStatorCurrentAmps = 0.0;
    public double rollerSupplyCurrentAmps = 0.0;
    public double rollerTempCelsius = 0.0;

    // ---- Motor 2: pivot ----
    public boolean pivotConnected = false;
    public double pivotVelocityRPM = 0.0;
    public double pivotPositionRotations = 0.0;
    public double pivotAngleDegrees = 0.0;
    public double pivotAppliedVolts = 0.0;
    public double pivotStatorCurrentAmps = 0.0;
    public double pivotSupplyCurrentAmps = 0.0;
    public double pivotTempCelsius = 0.0;

    // ---- Sensors ----
    public boolean beamBreakTripped = false;
  }

  /** Read all hardware into {@code inputs}. Called first thing every loop. */
  default void updateInputs(IntakeIOInputs inputs) {}

  // ---------------- rollers ----------------

  /** Closed-loop roller velocity in roller-shaft RPM. Positive pulls a ball IN. */
  default void setRollerVelocity(double rpm) {}

  /** Open-loop roller voltage, for the gentle hold on a captured ball. */
  default void setRollerVoltage(double volts) {}

  default void stopRollers() {}

  // ---------------- pivot ----------------

  /**
   * Closed-loop pivot position.
   *
   * @param degrees mechanism angle; 0 = horizontal, positive = up
   * @param useStiffSlot false = Slot 0 PositionVoltage (gentle, while swinging); true = Slot 1
   *     PositionTorqueCurrentFOC (stiff, near the target)
   */
  default void setPivotAngle(double degrees, boolean useStiffSlot) {}

  default void setPivotVoltage(double volts) {}

  default void stopPivot() {}

  /** Declares that the arm is physically at {@code currentAngleDegrees} right now. */
  default void zeroPivot(double currentAngleDegrees) {}

  default void setPivotBrakeMode(boolean brake) {}

  // ------------- live gain updates from LoggedTunableNumber -------------

  default void setRollerGains(double kP, double kI, double kD, double kS, double kV) {}

  default void setPivotSlot0Gains(double kP, double kI, double kD, double kG) {}

  default void setPivotSlot1Gains(double kP, double kI, double kD, double kG) {}

  // ------------- simulation hooks (no-ops on real hardware) -------------

  /** Tells the sim we are actively intaking, so it can fake a ball arriving. */
  default void setSimIntaking(boolean intaking) {}

  /** Live-tunable fake-pickup delay, pushed down from the subsystem. */
  default void setSimBallDelay(double seconds) {}
}
