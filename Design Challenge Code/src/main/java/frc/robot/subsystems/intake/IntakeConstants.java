package frc.robot.subsystems.intake;

import edu.wpi.first.math.system.plant.DCMotor;

/**
 * Every number the intake depends on lives here. The CAD is not final, so anything marked "May
 * change" should only ever be edited in this file; the TalonFX config, sim and unit conversions all
 * read from these constants.
 */
public final class IntakeConstants {
  private IntakeConstants() {}

  // ---------------------------------------------------------------- Hardware
  // Bench test board ID. May change on the full robot.
  public static final int CAN_ID = 0;

  /** "rio" for the roboRIO CAN bus. Change to the CANivore's name if the motor moves to one. */
  public static final String CAN_BUS = "rio";

  /** Flip if positive voltage spins the rollers outward. Positive must mean intake. */
  public static final boolean INVERTED = false;

  /**
   * Keeps the motor safe if the driver keeps holding the button after the ball is in. Default for
   * the live tunable under /Tuning/Intake/StatorLimitAmps.
   */
  public static final double STATOR_CURRENT_LIMIT_AMPS = 30.0;

  /** Safe range for the tunable stator current limit. */
  public static final double STATOR_LIMIT_MIN_AMPS = 20.0;

  public static final double STATOR_LIMIT_MAX_AMPS = 40.0;

  /** How many times to try applying the TalonFX config at startup before raising an alert. */
  public static final int CONFIG_ATTEMPTS = 5;

  public static final double CONFIG_TIMEOUT_SECS = 0.25;

  /** Motor rotations per roller rotation. 1.0 = direct drive. */
  public static final double GEAR_RATIO = 1.0; // May change: CAD not final

  /** Motor model used by the sim. */
  public static final DCMotor MOTOR = DCMotor.getKrakenX44(1);

  // ---------------------------------------------------------------- Control
  /**
   * Open-loop voltage while the intake button is held. Positive = intake. Starts slow; tune it live
   * under /Tuning/Intake/Volts.
   */
  public static final double INTAKE_VOLTS = 4.0;

  /**
   * Highest voltage the intake will ever run at. The tunable is clamped to 0..this, so a typo can't
   * spin the rollers outward or at full power.
   */
  public static final double INTAKE_MAX_VOLTS = 10.0;

  // ---------------------------------------------------------------- Simulation
  /**
   * Total moment of inertia of everything the one Kraken X44 spins (all five shafts on the side
   * plate, linked by belts: compression rollers, star wheel roller and the others), referred to the
   * compression roller. The placeholder value assumes two 1/2 in hex shafts, each with about four
   * 2 in compliant wheels plus pulleys, so it is likely too low.
   */
  // TODO: get real MOI once the wheels, pulleys and belts are in the CAD
  public static final double ROLLER_MOI_KG_M2 = 0.0002; // May change: CAD not final

  // Pretend football, used only by IntakeIOSim to load the rollers so the current bump shows on
  // graphs. Nothing on the real robot reads these.

  /** Torque the football puts on the rollers while it is squeezed through. A guess. */
  public static final double SIM_FOOTBALL_LOAD_TORQUE_NM = 0.3; // May change: CAD not final

  /** How long the rollers take to pull the football from the pocket into the robot. A guess. */
  public static final double SIM_FOOTBALL_TRANSIT_SECONDS = 0.5; // May change: CAD not final

  /** The rollers must spin inward at least this fast to grab the football. */
  public static final double SIM_FOOTBALL_ENGAGE_RPM = 100.0;

  // ---------------------------------------------------------------- Robot geometry (reference)
  // From the final CAD (Onshape "Part Studio 2", side plate "Part 31"). Shaft holes are 1.125 in
  // (1/2 in hex bearings). The compression pair is the top-middle shaft (28.75 in off the floor)
  // and the bottom-front shaft (23.25 in off the floor), 5.77 in apart center to center. Wheels
  // aren't modeled, so the wheel diameter comes from the CAD sketch circles.

  /** Compression wheel diameter, from the CAD sketch circles. */
  public static final double ROLLER_DIAMETER_INCHES = 2.0;

  /**
   * Direction the ball travels between the compression rollers, measured up from horizontal into
   * the robot. The roller pair is tilted 17.7 degrees from vertical.
   */
  public static final double INTAKE_ANGLE_DEGREES = 17.7;

  /**
   * Gap between the compression wheels: 5.77 in center distance minus two 1 in wheel radii. That
   * squeezes the 4.2 in football by about 0.4 in.
   */
  public static final double ROLLER_GAP_INCHES = 3.77;

  // ---------------------------------------------------------------- Game geometry (fixed)
  public static final double PLATFORM_HEIGHT_INCHES = 24.0;
  public static final double PLATFORM_WIDTH_INCHES = 13.0;
  public static final double PLATFORM_DEPTH_INCHES = 8.75;

  public static final double POCKET_DEPTH_INCHES = 1.5;
  public static final double POCKET_LENGTH_INCHES = 12.0;
  public static final double POCKET_WIDTH_INCHES = 7.875;

  public static final double FOOTBALL_LENGTH_INCHES = 7.5;
  public static final double FOOTBALL_WIDTH_INCHES = 4.2; // Measured: 4 1/5 in
}
