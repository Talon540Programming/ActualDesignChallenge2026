// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

/**
 * Placeholder constants for the football intake.
 *
 * <p>ANGLE CONVENTION: pivot angle in degrees, <b>0 = arm horizontal</b>, positive = up, negative =
 * below horizontal. This matches both {@link SingleJointedArmSim} and the TalonFX {@code
 * Arm_Cosine} gravity feedforward, so kG needs no offset math. Pick your mechanical zero to match.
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

  /** Motor rotations per full arm revolution (gearbox * any chain/belt stage). */
  public static final double PIVOT_GEAR_RATIO = 60.0; // TODO

  // ===================== CAN / DIO =====================

  /** "rio" for the roboRIO bus, or a CANivore name. */
  public static final String CAN_BUS_NAME = "rio"; // TODO

  public static final int ROLLER_CAN_ID = 20; // TODO
  public static final int PIVOT_CAN_ID = 21; // TODO
  public static final int BEAM_BREAK_DIO_CHANNEL = 0; // TODO

  /** Through-beam sensors usually pull the DIO LOW when broken, so raw get() reads false. */
  public static final boolean BEAM_BREAK_INVERTED = true; // TODO verify with a ball in hand

  public static final double BEAM_BREAK_DEBOUNCE_SEC = 0.06; // TODO

  // ============ Future CANcoder on the pivot (drop-in later) ============

  /** Flip true once a CANcoder is installed and zeroed. See IntakeIOReal#configurePivot. */
  public static final boolean PIVOT_USE_CANCODER = false; // TODO

  public static final int PIVOT_CANCODER_CAN_ID = 22; // TODO

  /** CANcoder reading in rotations with the arm at mechanism 0 deg (horizontal). */
  public static final double PIVOT_CANCODER_MAGNET_OFFSET_ROTATIONS = 0.0; // TODO

  /** Rotor rotations per CANcoder rotation. Equals the gear ratio if on the output shaft. */
  public static final double PIVOT_ROTOR_TO_CANCODER_RATIO = PIVOT_GEAR_RATIO; // TODO

  // =============== Pivot angles (deg, 0 = horizontal, + = up) ===============

  /** Arm fully up. Should be the hard stop you re-zero against. */
  public static final double PIVOT_STOWED_ANGLE_DEG = 95.0; // TODO

  /** Arm down, rollers on the carpet. Likely slightly negative. */
  public static final double PIVOT_DEPLOYED_ANGLE_DEG = -3.0; // TODO

  public static final double PIVOT_TOLERANCE_DEG = 2.0; // TODO

  /** 341's trick: inside this error band, hand off from the gentle slot to the stiff slot. */
  public static final double PIVOT_STIFF_SLOT_THRESHOLD_DEG = 30.0;

  public static final double PIVOT_MIN_ANGLE_DEG = -8.0; // TODO
  public static final double PIVOT_MAX_ANGLE_DEG = 100.0; // TODO

  // ===================== Roller setpoints =====================

  /** Roller-shaft RPM while intaking. Positive must pull the ball IN. */
  public static final double ROLLER_INTAKE_RPM = 2500.0; // TODO

  /** Roller-shaft RPM magnitude while ejecting; the subsystem applies the sign. */
  public static final double ROLLER_OUTTAKE_RPM = 1800.0; // TODO

  /** Small voltage squeezing the ball while stowed. 0 = just coast. */
  public static final double ROLLER_HOLD_VOLTS = 0.75; // TODO

  // ================ Direction + current limits ================

  /** TODO verify: positive roller output must pull a ball IN. */
  public static final boolean ROLLER_INVERTED = false; // TODO

  /** TODO verify: positive pivot output must RAISE the arm. */
  public static final boolean PIVOT_INVERTED = false; // TODO

  public static final double ROLLER_STATOR_CURRENT_LIMIT_AMPS = 80.0; // TODO
  public static final double ROLLER_SUPPLY_CURRENT_LIMIT_AMPS = 40.0; // TODO
  public static final double PIVOT_STATOR_CURRENT_LIMIT_AMPS = 60.0; // TODO
  public static final double PIVOT_SUPPLY_CURRENT_LIMIT_AMPS = 30.0; // TODO

  /** Caps the Slot 1 PositionTorqueCurrentFOC output. */
  public static final double PIVOT_PEAK_TORQUE_CURRENT_AMPS = 40.0; // TODO

  // ===================== Gains =====================

  // Roller velocity, Slot 0. Units: volts per roller rotation/s of error.
  public static final double ROLLER_KP = 0.15; // TODO
  public static final double ROLLER_KI = 0.0;
  public static final double ROLLER_KD = 0.0;
  public static final double ROLLER_KS = 0.15; // TODO volts to break friction
  public static final double ROLLER_KV = 0.118; // TODO volts per roller rotation/s

  // Pivot Slot 0: gentle PositionVoltage. Units: volts per mechanism rotation of error.
  public static final double PIVOT_SLOT0_KP = 24.0; // TODO
  public static final double PIVOT_SLOT0_KI = 0.0;
  public static final double PIVOT_SLOT0_KD = 0.5; // TODO
  public static final double PIVOT_SLOT0_KG = 0.3; // TODO volts to hold the arm horizontal

  // Pivot Slot 1: stiff PositionTorqueCurrentFOC. Units: AMPS per mechanism rotation of error.
  public static final double PIVOT_SLOT1_KP = 180.0; // TODO
  public static final double PIVOT_SLOT1_KI = 0.0;
  public static final double PIVOT_SLOT1_KD = 6.0; // TODO
  public static final double PIVOT_SLOT1_KG = 4.0; // TODO amps to hold the arm horizontal

  /**
   * PositionTorqueCurrentFOC is a Phoenix Pro LICENSED mode. Unlicensed, the request is rejected
   * and the arm goes limp exactly when it enters the stiff band. Set false to use PositionVoltage
   * on Slot 1 instead, and re-tune the Slot 1 gains in volts.
   */
  public static final boolean PIVOT_SLOT1_USE_TORQUE_CURRENT = true; // TODO check your licenses

  // ===================== Simulation =====================

  /** Pivot axis to the arm's CENTER OF MASS, meters. */
  public static final double SIM_PIVOT_ARM_LENGTH_METERS = 0.30; // TODO

  /** Total moving arm mass, kg. */
  public static final double SIM_PIVOT_MASS_KG = 2.5; // TODO

  /** Arm MOI about the pivot, kg*m^2. Rod-about-end estimate by default. */
  public static final double SIM_PIVOT_MOI_KG_M2 =
      SingleJointedArmSim.estimateMOI(SIM_PIVOT_ARM_LENGTH_METERS, SIM_PIVOT_MASS_KG); // TODO

  /** Rollers + both plates + belts, referred to the roller shaft, kg*m^2. */
  public static final double SIM_ROLLER_MOI_KG_M2 = 0.004; // TODO

  /** Default seconds of intaking before the sim fakes a ball. Tunable live at runtime. */
  public static final double SIM_BALL_PICKUP_DELAY_SEC = 1.5;

  /** Seconds of reverse rollers before the sim drops the ball. */
  public static final double SIM_BALL_EJECT_SEC = 0.25;
}
