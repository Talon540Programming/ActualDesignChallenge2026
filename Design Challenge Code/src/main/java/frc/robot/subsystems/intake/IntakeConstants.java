package frc.robot.subsystems.intake;

/**
 * All default numbers for the intake live here. Anything that may need tuning is also wrapped in a
 * LoggedTunableNumber inside IntakeSubsystem, which uses these values as its defaults.
 */
public final class IntakeConstants {
  private IntakeConstants() {}

  // ---------------- Tuning ----------------
  // true = tunable numbers can be changed live from Elastic.
  // Set to false at competition so nobody changes values by accident.
  public static final boolean TUNING_MODE = true;

  // NetworkTables table that holds the tunable numbers
  public static final String TUNING_TABLE = "/Intake/Tuning/";

  // ---------------- Hardware ----------------
  public static final int MOTOR_CAN_ID = 20;
  public static final boolean MOTOR_INVERTED = false;

  // ---------------- Current limits ----------------
  // The jam current threshold below MUST be lower than the stator limit,
  // otherwise the motor can never reach it and jams are never detected.
  public static final double STATOR_CURRENT_LIMIT_AMPS = 80.0;
  public static final double SUPPLY_CURRENT_LIMIT_AMPS = 40.0;

  // ---------------- Velocity gains (Slot 0) ----------------
  // Phoenix 6 units: volts per rotation-per-second (rps)
  public static final double DEFAULT_KP = 0.1; // volts per rps of error
  public static final double DEFAULT_KS = 0.15; // volts to overcome friction
  public static final double DEFAULT_KV = 0.12; // ~12 V / 100 rps (Kraken X60 free speed)

  // ---------------- Speeds ----------------
  // Kraken X60 free speed is about 6000 RPM, so aim slightly below it so the target is reachable.
  public static final double DEFAULT_FORWARD_RPM = 5500.0;
  // Reverse speed is stored as a positive magnitude; the subsystem makes it negative.
  public static final double DEFAULT_REVERSE_RPM = 5500.0;

  // ---------------- Jam detection ----------------
  public static final double DEFAULT_JAM_CURRENT_AMPS = 60.0; // stator current above this...
  public static final double DEFAULT_JAM_RPM = 1000.0; // ...while speed is below this...
  public static final double DEFAULT_JAM_DEBOUNCE_SEC = 0.25; // ...for longer than this = jam

  // ---------------- Unjam ----------------
  public static final double DEFAULT_UNJAM_TIME_SEC = 3.0; // how long to reverse when jammed
  // A jam within this many seconds after an unjam finishes counts as "jammed again"
  // and puts the intake in STOPPED_JAMMED instead of trying another unjam.
  public static final double DEFAULT_REJAM_WINDOW_SEC = 1.0;

  // ---------------- Signals ----------------
  public static final double SIGNAL_UPDATE_HZ = 50.0; // matches the 20 ms robot loop
}
