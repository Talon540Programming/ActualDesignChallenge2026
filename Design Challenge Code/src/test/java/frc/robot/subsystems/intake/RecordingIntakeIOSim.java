// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

/**
 * The real {@link IntakeIOSim} physics, plus a record of the last thing the subsystem asked the IO
 * layer to do.
 *
 * <p>This exists because the interesting outputs of {@link Intake} -- which pivot slot it picked,
 * which roller mode it used -- only leave the subsystem through {@link IntakeIO} calls and through
 * AdvantageKit log fields. The {@code Logger} is a no-op in unit tests (it is never started), so the
 * IO boundary is the honest place to observe them. Asserting here also checks the thing that
 * actually matters on the real robot: what reaches the motor controller.
 */
class RecordingIntakeIOSim extends IntakeIOSim {

  /** Which roller control mode the subsystem last used. */
  enum RollerCommand {
    /** Nothing commanded yet. */
    NONE,
    /** {@link IntakeIO#setRollerVelocity(double)}. */
    VELOCITY,
    /** {@link IntakeIO#setRollerVoltage(double)}. */
    VOLTAGE,
    /** {@link IntakeIO#stopRollers()}. */
    STOP
  }

  RollerCommand lastRollerCommand = RollerCommand.NONE;

  /** Setpoint from the last {@link #setRollerVelocity(double)}, in roller-shaft RPM. */
  double lastRollerVelocityRpm = Double.NaN;

  /** Output from the last {@link #setRollerVoltage(double)}. */
  double lastRollerVolts = Double.NaN;

  /** Target from the last {@link #setPivotAngle(double, boolean)}, already clamped by Intake. */
  double lastPivotTargetDeg = Double.NaN;

  /** {@code true} = Slot 1 (stiff), {@code false} = Slot 0 (gentle). */
  boolean lastUseStiffSlot;

  /** Counts the Slot 0 -> Slot 1 and Slot 1 -> Slot 0 flips, so a chattering handoff is visible. */
  int slotChangeCount = 0;

  private boolean pivotEverCommanded = false;

  @Override
  public void setRollerVelocity(double rpm) {
    lastRollerCommand = RollerCommand.VELOCITY;
    lastRollerVelocityRpm = rpm;
    super.setRollerVelocity(rpm);
  }

  @Override
  public void setRollerVoltage(double volts) {
    lastRollerCommand = RollerCommand.VOLTAGE;
    lastRollerVolts = volts;
    super.setRollerVoltage(volts);
  }

  @Override
  public void stopRollers() {
    lastRollerCommand = RollerCommand.STOP;
    super.stopRollers();
  }

  @Override
  public void setPivotAngle(double degrees, boolean useStiffSlot) {
    if (pivotEverCommanded && useStiffSlot != lastUseStiffSlot) {
      slotChangeCount++;
    }
    pivotEverCommanded = true;
    lastPivotTargetDeg = degrees;
    lastUseStiffSlot = useStiffSlot;
    super.setPivotAngle(degrees, useStiffSlot);
  }
}
