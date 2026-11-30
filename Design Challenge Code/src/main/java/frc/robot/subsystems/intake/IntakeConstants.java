package frc.robot.subsystems.intake;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

/**
 * Every number the intake depends on lives here. The CAD is not final, so anything marked "May
 * change" should only ever be edited in this file; the TalonFX config, sim and unit conversions all
 * read from these constants.
 */
public final class IntakeConstants {
  private IntakeConstants() {}

  // ---------------------------------------------------------------- Hardware
  /** TODO: set the real CAN ID once the robot is wired. */
  public static final int CAN_ID = 20;

  /** "rio" for the roboRIO CAN bus. Change to the CANivore's name if the motor moves to one. */
  public static final String CAN_BUS = "rio";

  /** Flip if positive voltage spins the rollers outward. Positive must mean intake. */
  public static final boolean INVERTED = false;

  /** Keeps the motor safe if the driver keeps holding the button after the ball is in. */
  public static final double STATOR_CURRENT_LIMIT_AMPS = 30.0;

  /** Motor rotations per roller rotation. 1.0 = direct drive. */
  public static final double GEAR_RATIO = 1.0; // May change: CAD not final

  /** Motor model, shared by the default kV and the sim. */
  public static final DCMotor MOTOR = DCMotor.getKrakenX44(1);

  // ---------------------------------------------------------------- Control
  /** Roller velocity while the intake button is held. */
  public static final double INTAKE_VELOCITY_RPM = 1000.0;

  // Default Slot0 gains, in volts per roller rotation/second (Phoenix 6 VelocityVoltage units).
  // These are starting points only; tune them live under /Tuning/Intake/.
  public static final double KP = 0.1;
  public static final double KI = 0.0;
  public static final double KD = 0.0;
  public static final double KS = 0.1;

  /** 12 V divided by the roller's free speed in rotations/second, so it tracks GEAR_RATIO. */
  public static final double KV =
      12.0 / (Units.radiansToRotations(MOTOR.freeSpeedRadPerSec) / GEAR_RATIO);

  // ---------------------------------------------------------------- Football detection
  // No sensor: the rollers draw extra current while they pull the football through. Defaults are
  // starting points; tune them live under /Tuning/Intake/ on the real robot.

  /** Stator current that means the rollers are pulling a football. Keep it below the current limit. */
  public static final double FOOTBALL_CURRENT_THRESHOLD_AMPS = 15.0; // May change: CAD not final

  /** How long the current must stay above the threshold before we say we have the football. */
  public static final double FOOTBALL_DEBOUNCE_SECONDS = 0.1;

  /** Current is ignored for this long after the button is pressed, so spin-up isn't a false hit. */
  public static final double SPIN_UP_IGNORE_SECONDS = 0.25;

  // ---------------------------------------------------------------- Simulation
  /**
   * Total moment of inertia of both rollers about their axes. TODO: get real MOI from CAD. The
   * placeholder value assumes two 1/2 in hex shafts, each with about four 2 in compliant wheels
   * plus pulleys.
   */
  public static final double ROLLER_MOI_KG_M2 = 0.0002; // May change: CAD not final

  /** Torque the football puts on the rollers while it is squeezed through. A guess. */
  public static final double SIM_FOOTBALL_LOAD_TORQUE_NM = 0.3; // May change: CAD not final

  /** How long the rollers take to pull the football from the pocket into the robot. A guess. */
  public static final double SIM_FOOTBALL_TRANSIT_SECONDS = 0.5; // May change: CAD not final

  /** The rollers must spin inward at least this fast to grab the football. */
  public static final double SIM_FOOTBALL_ENGAGE_RPM = 100.0;

  // ---------------------------------------------------------------- Robot geometry (reference)
  /** TODO: measure from CAD. */
  public static final double ROLLER_DIAMETER_INCHES = 2.0; // May change: CAD not final

  /** Intake head angle, measured down from horizontal. TODO: measure from CAD. */
  public static final double INTAKE_ANGLE_DEGREES = 45.0; // May change: CAD not final

  /** Gap between the two rollers. TODO: measure from CAD. */
  public static final double ROLLER_GAP_INCHES = 3.5; // May change: CAD not final

  // ---------------------------------------------------------------- Game geometry (fixed)
  public static final double PLATFORM_HEIGHT_INCHES = 24.0;
  public static final double PLATFORM_WIDTH_INCHES = 13.0;
  public static final double PLATFORM_DEPTH_INCHES = 8.75;

  public static final double POCKET_DEPTH_INCHES = 1.5;
  public static final double POCKET_LENGTH_INCHES = 12.0;
  public static final double POCKET_WIDTH_INCHES = 7.875;

  public static final double FOOTBALL_LENGTH_INCHES = 7.5;
  public static final double FOOTBALL_WIDTH_INCHES = 4.2;
}
