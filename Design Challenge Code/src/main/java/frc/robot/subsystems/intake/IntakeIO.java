package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

/** Hardware abstraction for the intake. Implemented by {@link IntakeIOReal} and {@link IntakeIOSim}. */
public interface IntakeIO {
  /** Everything the subsystem reads from the hardware. AdvantageKit logs and replays this. */
  @AutoLog
  public static class IntakeIOInputs {
    public boolean motorConnected = true;
    public double velocityRPM = 0.0;
    public double positionRotations = 0.0;
    public double appliedVolts = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double statorCurrentAmps = 0.0;
    public double tempCelsius = 0.0;

    /** True when the beam break is blocked (a ball is in the beam). Already corrected for polarity. */
    public boolean beamBroken = false;
  }

  /** Reads the latest hardware values into {@code inputs}. */
  public default void updateInputs(IntakeIOInputs inputs) {}

  /**
   * Run the intake shaft at a velocity. Positive pulls the ball in, negative pushes it out.
   *
   * @param rpm Target speed in RPM at the intake shaft
   */
  public default void setVelocityRPM(double rpm) {}

  /** Stop the motor. */
  public default void stop() {}

  /** Update the velocity control gains (volts, intake-shaft rotations per second). */
  public default void setPID(double kP, double kD, double kS, double kV) {}

  /** Update the motor current limits in amps. */
  public default void setCurrentLimits(double statorAmps, double supplyAmps) {}
}
