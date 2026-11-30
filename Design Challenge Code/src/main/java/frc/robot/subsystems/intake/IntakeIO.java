package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware layer for the intake. The subsystem only talks to this interface, so the real motor can
 * be swapped for a simulated or empty version without changing any subsystem logic.
 */
public interface IntakeIO {

  /** Sensor values read from the motor each loop. @AutoLog generates IntakeIOInputsAutoLogged. */
  @AutoLog
  public static class IntakeIOInputs {
    public boolean connected = false;
    public double velocityRPM = 0.0;
    public double positionRotations = 0.0;
    public double appliedVolts = 0.0;
    public double statorCurrentAmps = 0.0;
    public double temperatureCelsius = 0.0;
  }

  /** Reads the latest sensor values into the inputs object. */
  default void updateInputs(IntakeIOInputs inputs) {}

  /** Applies a voltage to the motor (negative = reverse). */
  default void setVoltage(double volts) {}

  /** Stops the motor. */
  default void stop() {}
}
