// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

/**
 * Constants for the football intake.
 *
 * <p>The intake is <b>fixed to the robot frame</b>. The rollers sit at the bottom position
 * permanently, so there is no pivot, no arm, and no angle anywhere in this subsystem. A single
 * Kraken X60 on a TalonFX drives the roller hex shafts and, through belts at two different ratios,
 * the pair of guide plates that turn the football into position.
 */
public final class IntakeConstants {
  private IntakeConstants() {}

  // ===================== Gear + pulley ratios =====================

  /** Motor rotations per roller rotation (motor -> roller shaft). */
  public static final double ROLLER_GEAR_RATIO = 2.0; // TODO

  /** Roller-shaft rotations per FAST plate rotation = (plate teeth)/(driver teeth). Log only. */
  public static final double PLATE_FAST_PULLEY_RATIO = 1.0; // TODO

  /** Same for the SLOW plate. The mismatch between these is what twists the football. */
  public static final double PLATE_SLOW_PULLEY_RATIO = 1.6; // TODO

  // ===================== CAN =====================

  /** "rio" for the roboRIO bus, or a CANivore name. */
  public static final String CAN_BUS_NAME = "rio"; // TODO

  public static final int ROLLER_CAN_ID = 20; // TODO

  // ===================== Roller setpoints =====================

  /**
   * Roller-shaft RPM while intaking. Positive must pull the ball IN.
   *
   * <p>At {@link #ROLLER_GEAR_RATIO} = 2.0 the roller free-speeds near 2900 RPM, so 1800 is about
   * 62% of free speed -- roughly 4.8 m/s of surface speed on 2" compliant wheels. That fraction is
   * chosen deliberately: it leaves both torque headroom and, more importantly, several volts of
   * headroom under the 12 V rail for the voltage half of ball detection to show up in.
   */
  public static final double ROLLER_INTAKE_RPM = 1800.0; // TODO

  /** Roller-shaft RPM magnitude while ejecting; the subsystem applies the sign. Deliberately slow. */
  public static final double ROLLER_OUTTAKE_RPM = 900.0; // TODO

  /** Small voltage squeezing a captured ball while HOLDING. 0 = just coast. */
  public static final double ROLLER_HOLD_VOLTS = 0.75; // TODO

  // ===================== Ball detection (sensorless) =====================

  /*
   * No beam break. A football in the rollers is a torque load: it drags the roller shaft down from
   * its velocity setpoint, and the Slot 0 velocity PID answers by pushing more voltage at it. So a
   * ball looks like LOW RPM *and* HIGH APPLIED VOLTAGE at the same time. Either signal alone is
   * ambiguous -- spin-up is also low RPM and high voltage -- hence the AND, the startup delay, and
   * the debounce.
   *
   * All four of these are LoggedTunableNumbers in Intake, under SmartDashboard/Tuning/Intake, so
   * they can be dialled in from Elastic with the real mechanism in front of you. The defaults below
   * bracket what the SIM does at the setpoints above: roughly 1820 RPM at 7.5 V unloaded, falling to
   * roughly 620 RPM at 10.6 V with a football in the rollers. Re-measure both baselines on the real
   * mechanism and re-centre these between them.
   */

  /**
   * Below this roller-shaft RPM, the rollers are considered bogged down. Must sit comfortably under
   * the free-running speed the rollers actually settle at while intaking with nothing in them.
   */
  public static final double BALL_DETECT_RPM_THRESHOLD = 1000.0; // TODO measure free-running RPM

  /**
   * Above this applied voltage, the velocity loop is considered to be fighting something. Must sit
   * comfortably ABOVE the voltage the loop uses to hold the setpoint unloaded -- which depends on
   * {@link #ROLLER_KV} and on {@link #ROLLER_INTAKE_RPM}, so re-check this if either changes.
   */
  public static final double BALL_DETECT_VOLTS_THRESHOLD = 9.0; // TODO measure unloaded volts

  /**
   * Ignore the detection condition for this long after the rollers start. Spin-up is low RPM at
   * high voltage, i.e. indistinguishable from a ball, so it has to be masked out.
   */
  public static final double BALL_DETECT_STARTUP_DELAY_SEC = 0.30; // TODO

  /** The condition must hold this long continuously before the ball is declared captured. */
  public static final double BALL_DETECT_DEBOUNCE_SEC = 0.10; // TODO

  // ================ Direction + current limits ================

  /** TODO verify: positive roller output must pull a ball IN. */
  public static final boolean ROLLER_INVERTED = false; // TODO

  public static final double ROLLER_STATOR_CURRENT_LIMIT_AMPS = 80.0; // TODO
  public static final double ROLLER_SUPPLY_CURRENT_LIMIT_AMPS = 40.0; // TODO

  // ===================== Gains =====================

  // Roller velocity, Slot 0. Units: volts per roller rotation/s of error.
  public static final double ROLLER_KP = 0.15; // TODO
  public static final double ROLLER_KI = 0.0;
  public static final double ROLLER_KD = 0.0;
  public static final double ROLLER_KS = 0.15; // TODO volts to break friction

  /**
   * Volts per roller rotation/s. Because {@code Feedback.SensorToMechanismRatio} is set to {@link
   * #ROLLER_GEAR_RATIO}, this must be in ROLLER-shaft units, not motor units: a Kraken X60 FOC
   * free-speeds near 5800 RPM, which is 2900 RPM = 48.3 rot/s at the roller, so 12 / 48.3 = 0.248.
   */
  public static final double ROLLER_KV = 0.248; // TODO confirm with a sysid or kV measurement

  // ===================== Simulation =====================

  /** Rollers + both plates + belts, referred to the roller shaft, kg*m^2. */
  public static final double SIM_ROLLER_MOI_KG_M2 = 0.004; // TODO

  /**
   * Sim only: the football's drag on the rollers while the sim-ball button is held, expressed as an
   * opposing voltage.
   *
   * <p>A constant opposing torque on a DC motor is equivalent to a constant voltage subtracted from
   * what the motor sees, so {@link IntakeIOSim} just takes this off the commanded voltage before
   * handing it to the FlywheelSim. Nothing fakes the detection: the RPM genuinely sags, the velocity
   * PID genuinely pushes more voltage, and the subsystem's real detection code sees it.
   *
   * <p>Sized to drop the rollers from roughly 1820 RPM to roughly 620, and raise applied voltage
   * from roughly 7.5 V to roughly 10.6 V -- either side of the thresholds above.
   */
  public static final double SIM_BALL_LOAD_VOLTS = 8.0;
}
