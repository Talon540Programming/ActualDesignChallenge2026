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

  // ---------------- Output voltages ----------------
  // Voltage control: the TalonFX applies this many volts no matter how charged the battery is.
  // A Kraken X60 spins about 500 RPM per volt with no load, so 9 V is roughly 4500 RPM.
  // Staying below 12 V leaves headroom for when the battery sags during a match.
  public static final double DEFAULT_FORWARD_VOLTS = 9.0;
  // Reverse voltage is stored as a positive magnitude; the subsystem makes it negative.
  public static final double DEFAULT_REVERSE_VOLTS = 9.0;

  // ---------------- Jam detection ----------------
  public static final double DEFAULT_JAM_CURRENT_AMPS = 60.0; // stator current above this...
  public static final double DEFAULT_JAM_RPM = 1000.0; // ...while speed is below this...
  public static final double DEFAULT_JAM_DEBOUNCE_SEC = 0.25; // ...for longer than this = jam

  // ---------------- Unjam ----------------
  public static final double DEFAULT_UNJAM_TIME_SEC = 3.0; // how long to reverse when jammed
  // A jam within this many seconds after an unjam finishes counts as "jammed again"
  // and puts the intake in STOPPED_JAMMED instead of trying another unjam.
  public static final double DEFAULT_REJAM_WINDOW_SEC = 1.0;

  // ---------------- Simulation ----------------
  // Rotating inertia of the roller as seen by the motor. Guessed; bigger = slower spin-up in sim.
  public static final double SIM_MOI_KG_M2 = 0.001;

  // ---------------- Signals ----------------
  public static final double SIGNAL_UPDATE_HZ = 50.0; // matches the 20 ms robot loop
}
