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
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(IntakeIOInputs inputs) {}

  /** Closed-loop roller velocity. Positive = intake. */
  public default void setVelocity(double rpm) {}

  /** Open-loop voltage, for testing. Positive = intake. */
  public default void setVoltage(double volts) {}

  /** Stops the rollers (brake mode on real hardware). */
  public default void stop() {}

  /** Sets the velocity gains, in volts per roller rotation/second. */
  public default void setPID(double kP, double kI, double kD, double kS, double kV) {}
}
