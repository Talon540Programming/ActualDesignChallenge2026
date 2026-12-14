package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

/** Hardware abstraction for the intake rollers. An empty implementation is used for log replay. */
public interface IntakeIO {
  @AutoLog
  public static class IntakeIOInputs {
    public boolean motorConnected = false;
    public double velocityRPM = 0.0;
    public double positionRotations = 0.0;
    public double appliedVolts = 0.0;
    public double statorCurrentAmps = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
    /** Battery voltage at the motor controller. Roller speed follows it under open-loop control. */
    public double supplyVolts = 0.0;

    /** Motor (rotor) speed. Equals velocityRPM x GEAR_RATIO; use it to check the gear ratio. */
    public double motorVelocityRPM = 0.0;

    /** True while the stator current limit is cutting motor output (stalled or jammed rollers). */
    public boolean statorLimitActive = false;

    // Motor controller faults.
    public boolean hardwareFault = false;
    public boolean overTempFault = false;
    public boolean undervoltageFault = false;
    public boolean bootDuringEnableFault = false;
    /** A Phoenix Pro feature (like FOC) was used without a license; the motor won't run. */
    public boolean unlicensedFeatureFault = false;
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(IntakeIOInputs inputs) {}

  /** Open-loop voltage. Positive = intake. */
  public default void setVoltage(double volts) {}

  /** Stops the rollers (brake mode on real hardware). */
  public default void stop() {}

  /** Sets the motor's stator current limit. */
  public default void setCurrentLimit(double amps) {}
}
