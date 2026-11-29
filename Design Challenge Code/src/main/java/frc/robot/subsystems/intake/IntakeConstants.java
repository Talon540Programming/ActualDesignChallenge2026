package frc.robot.subsystems.intake;

import frc.robot.util.LoggedTunableNumber;

/**
 * Constants for the intake subsystem.
 *
 * <p>Anything marked TODO is a placeholder that must be set to match the real robot. Values that
 * are {@link LoggedTunableNumber}s show up under "Tuning/Intake" in NetworkTables (and therefore
 * Elastic / AdvantageScope) and can be edited live while the robot or simulation is running.
 */
public final class IntakeConstants {
  private IntakeConstants() {}

  // ---------------------------------------------------------------------------------------------
  // Hardware (fixed at startup, not tunable)
  // ---------------------------------------------------------------------------------------------

  /** TODO: CAN ID of the Kraken (set in Phoenix Tuner X). */
  public static final int motorCanId = 10;

  /** CAN bus name. "rio" is the roboRIO's built-in bus. Use the CANivore's name if it is on one. */
  public static final String canBusName = "rio";

  /** TODO: roboRIO DIO port the beam break is wired to. */
  public static final int beamBreakDioPort = 0;

  /**
   * Most NPN beam breaks read LOW when the beam is blocked. Set to false if yours reads HIGH when
   * blocked. TODO: verify on the robot (watch Intake/BeamBroken in AdvantageScope).
   */
  public static final boolean beamBreakActiveLow = true;

  /** Positive motor output must pull the ball IN. Flip this if the rollers spin the wrong way. */
  public static final boolean motorInverted = false;

  /** Brake holds the rollers (and the ball) when stopped. Coast lets them spin freely. */
  public static final boolean brakeWhenStopped = true;

  /**
   * TODO: Motor rotations per intake shaft rotation (a 2:1 reduction is 2.0). All velocities in
   * this subsystem are measured at the intake shaft, not the motor.
   */
  public static final double motorToShaftReduction = 1.0;

  /** Time the beam break reading must be stable before it is trusted. */
  public static final double beamDebounceSeconds = 0.04;

  // ---------------------------------------------------------------------------------------------
  // Tunable behavior
  // ---------------------------------------------------------------------------------------------

  /** Intake shaft speed while pulling the ball in (RPM at the shaft). TODO: tune. */
  public static final LoggedTunableNumber intakeRPM =
      new LoggedTunableNumber("Intake/IntakeRPM", 2000.0);

  /** Intake shaft speed while pushing the ball out (RPM at the shaft). TODO: tune. */
  public static final LoggedTunableNumber ejectRPM =
      new LoggedTunableNumber("Intake/EjectRPM", 2000.0);

  /**
   * How long to keep ejecting after the beam break stops seeing the ball. The ball usually leaves
   * the beam well before it has left the wheels, so this is what actually clears it. TODO: tune.
   */
  public static final LoggedTunableNumber ejectExtraSeconds =
      new LoggedTunableNumber("Intake/EjectExtraSeconds", 0.5);

  /**
   * Safety limit on a single eject. If the ball has not cleared the beam by then (a jam or a stuck
   * sensor), the motor stops. An eject keeps running after the button is released, so this is what
   * prevents it from running forever. TODO: tune.
   */
  public static final LoggedTunableNumber ejectMaxSeconds =
      new LoggedTunableNumber("Intake/EjectMaxSeconds", 3.0);

  // Velocity control gains (TalonFX Slot 0, units are volts and intake-shaft rotations/second).
  // kV is the main term: roughly 12 V / (free speed in rotations per second at the shaft). The
  // default below assumes a Kraken X60 (about 100 rps free speed). TODO: tune on the robot.
  public static final LoggedTunableNumber kP = new LoggedTunableNumber("Intake/kP", 0.15);
  public static final LoggedTunableNumber kD = new LoggedTunableNumber("Intake/kD", 0.0);
  public static final LoggedTunableNumber kS = new LoggedTunableNumber("Intake/kS", 0.0);
  public static final LoggedTunableNumber kV =
      new LoggedTunableNumber("Intake/kV", 0.12 * motorToShaftReduction);

  // Current limits. Lower limits protect the ball and the gears if the rollers jam.
  public static final LoggedTunableNumber statorCurrentLimitAmps =
      new LoggedTunableNumber("Intake/StatorCurrentLimitAmps", 40.0);
  public static final LoggedTunableNumber supplyCurrentLimitAmps =
      new LoggedTunableNumber("Intake/SupplyCurrentLimitAmps", 30.0);

  // ---------------------------------------------------------------------------------------------
  // Simulation only
  // ---------------------------------------------------------------------------------------------

  /** Moment of inertia of the rollers and shafts in kg*m^2. A rough guess is fine. */
  public static final double simMomentOfInertia = 0.003;

  /** Seconds the simulated ball takes to travel from the wall to fully inside at full speed. */
  public static final LoggedTunableNumber simBallTravelSeconds =
      new LoggedTunableNumber("Intake/Sim/BallTravelSeconds", 0.6);

  /** How far in (0 = at the wall, 1 = fully inside) the simulated ball is when the beam trips. */
  public static final double simBeamBreakProgress = 0.8;

  /** Seconds a ball that is not gripped takes to slide from fully in back down to the pegs. */
  public static final LoggedTunableNumber simBallFallSeconds =
      new LoggedTunableNumber("Intake/Sim/BallFallSeconds", 0.5);

  /** Rollers must spin faster than this (rotations/second) to move the simulated ball. */
  public static final double simMinWheelRps = 1.0;
}
