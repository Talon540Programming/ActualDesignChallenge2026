// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DigitalInput;

/** Two Kraken X60s on Phoenix 6, plus a beam break on a DIO port. */
public class IntakeIOReal implements IntakeIO {
  private static final CANBus CAN_BUS = new CANBus(IntakeConstants.CAN_BUS_NAME);

  private final TalonFX roller = new TalonFX(IntakeConstants.ROLLER_CAN_ID, CAN_BUS);
  private final TalonFX pivot = new TalonFX(IntakeConstants.PIVOT_CAN_ID, CAN_BUS);
  private final DigitalInput beamBreak = new DigitalInput(IntakeConstants.BEAM_BREAK_DIO_CHANNEL);

  // ---- TODO CANcoder drop-in: uncomment this field, then flip PIVOT_USE_CANCODER true ----
  // private final CANcoder pivotEncoder =
  //     new CANcoder(IntakeConstants.PIVOT_CANCODER_CAN_ID, IntakeConstants.CAN_BUS_NAME);

  private final TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
  private final TalonFXConfiguration pivotConfig = new TalonFXConfiguration();

  // Control requests, allocated once and mutated in place (Phoenix 6 best practice).
  private final VelocityVoltage rollerVelocityReq = new VelocityVoltage(0.0).withSlot(0);
  private final VoltageOut rollerVoltageReq = new VoltageOut(0.0);
  private final PositionVoltage pivotGentleReq = new PositionVoltage(0.0).withSlot(0);
  private final PositionTorqueCurrentFOC pivotStiffTorqueReq =
      new PositionTorqueCurrentFOC(0.0).withSlot(1);
  private final PositionVoltage pivotStiffVoltageReq = new PositionVoltage(0.0).withSlot(1);
  private final VoltageOut pivotVoltageReq = new VoltageOut(0.0);
  private final NeutralOut neutral = new NeutralOut();

  // Roller signals: in ROLLER-SHAFT units thanks to Feedback.SensorToMechanismRatio.
  private final StatusSignal<AngularVelocity> rollerVelocity = roller.getVelocity();
  private final StatusSignal<Angle> rollerPosition = roller.getPosition();
  private final StatusSignal<Voltage> rollerVolts = roller.getMotorVoltage();
  private final StatusSignal<Current> rollerStatorCurrent = roller.getStatorCurrent();
  private final StatusSignal<Current> rollerSupplyCurrent = roller.getSupplyCurrent();
  private final StatusSignal<Temperature> rollerTemp = roller.getDeviceTemp();

  // Pivot signals: in ARM units (mechanism rotations).
  private final StatusSignal<AngularVelocity> pivotVelocity = pivot.getVelocity();
  private final StatusSignal<Angle> pivotPosition = pivot.getPosition();
  private final StatusSignal<Voltage> pivotVolts = pivot.getMotorVoltage();
  private final StatusSignal<Current> pivotStatorCurrent = pivot.getStatorCurrent();
  private final StatusSignal<Current> pivotSupplyCurrent = pivot.getSupplyCurrent();
  private final StatusSignal<Temperature> pivotTemp = pivot.getDeviceTemp();

  public IntakeIOReal() {
    configureRoller();
    configurePivot();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        rollerVelocity,
        rollerPosition,
        rollerVolts,
        rollerStatorCurrent,
        rollerSupplyCurrent,
        pivotVelocity,
        pivotPosition,
        pivotVolts,
        pivotStatorCurrent,
        pivotSupplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(4.0, rollerTemp, pivotTemp);
    roller.optimizeBusUtilization();
    pivot.optimizeBusUtilization();

    // Boot assumption: the arm is resting on the stow hard stop.
    zeroPivot(IntakeConstants.PIVOT_STOWED_ANGLE_DEG);
  }

  private void configureRoller() {
    rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    rollerConfig.MotorOutput.Inverted =
        IntakeConstants.ROLLER_INVERTED
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;

    rollerConfig.CurrentLimits.StatorCurrentLimit =
        IntakeConstants.ROLLER_STATOR_CURRENT_LIMIT_AMPS;
    rollerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    rollerConfig.CurrentLimits.SupplyCurrentLimit =
        IntakeConstants.ROLLER_SUPPLY_CURRENT_LIMIT_AMPS;
    rollerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    // Every position/velocity signal and setpoint is now in roller-shaft units.
    rollerConfig.Feedback.SensorToMechanismRatio = IntakeConstants.ROLLER_GEAR_RATIO;

    rollerConfig.Slot0.kP = IntakeConstants.ROLLER_KP;
    rollerConfig.Slot0.kI = IntakeConstants.ROLLER_KI;
    rollerConfig.Slot0.kD = IntakeConstants.ROLLER_KD;
    rollerConfig.Slot0.kS = IntakeConstants.ROLLER_KS;
    rollerConfig.Slot0.kV = IntakeConstants.ROLLER_KV;

    applyConfig(roller, rollerConfig);
  }

  private void configurePivot() {
    pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    pivotConfig.MotorOutput.Inverted =
        IntakeConstants.PIVOT_INVERTED
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;

    pivotConfig.CurrentLimits.StatorCurrentLimit = IntakeConstants.PIVOT_STATOR_CURRENT_LIMIT_AMPS;
    pivotConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    pivotConfig.CurrentLimits.SupplyCurrentLimit = IntakeConstants.PIVOT_SUPPLY_CURRENT_LIMIT_AMPS;
    pivotConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    pivotConfig.TorqueCurrent.PeakForwardTorqueCurrent =
        IntakeConstants.PIVOT_PEAK_TORQUE_CURRENT_AMPS;
    pivotConfig.TorqueCurrent.PeakReverseTorqueCurrent =
        -IntakeConstants.PIVOT_PEAK_TORQUE_CURRENT_AMPS;

    // Built-in rotor encoder, scaled so 1.0 == one full arm revolution.
    pivotConfig.Feedback.SensorToMechanismRatio = IntakeConstants.PIVOT_GEAR_RATIO;

    if (IntakeConstants.PIVOT_USE_CANCODER) {
      // ---- TODO CANcoder drop-in: uncomment along with the field above ----
      // CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
      // encoderConfig.MagnetSensor.MagnetOffset =
      //     IntakeConstants.PIVOT_CANCODER_MAGNET_OFFSET_ROTATIONS;
      // pivotEncoder.getConfigurator().apply(encoderConfig);
      //
      // pivotConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
      // pivotConfig.Feedback.FeedbackRemoteSensorID = IntakeConstants.PIVOT_CANCODER_CAN_ID;
      // pivotConfig.Feedback.RotorToSensorRatio = IntakeConstants.PIVOT_ROTOR_TO_CANCODER_RATIO;
      // // With the CANcoder on the arm shaft the remaining ratio is 1:1.
      // pivotConfig.Feedback.SensorToMechanismRatio = 1.0;
    }

    pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
        degreesToRotations(IntakeConstants.PIVOT_MAX_ANGLE_DEG);
    pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
        degreesToRotations(IntakeConstants.PIVOT_MIN_ANGLE_DEG);

    // Slot 0: gentle, voltage. Used while the arm is still far from its target.
    pivotConfig.Slot0.kP = IntakeConstants.PIVOT_SLOT0_KP;
    pivotConfig.Slot0.kI = IntakeConstants.PIVOT_SLOT0_KI;
    pivotConfig.Slot0.kD = IntakeConstants.PIVOT_SLOT0_KD;
    pivotConfig.Slot0.kG = IntakeConstants.PIVOT_SLOT0_KG;
    pivotConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

    // Slot 1: stiff, torque current. Used for the last 30 deg and the hold.
    pivotConfig.Slot1.kP = IntakeConstants.PIVOT_SLOT1_KP;
    pivotConfig.Slot1.kI = IntakeConstants.PIVOT_SLOT1_KI;
    pivotConfig.Slot1.kD = IntakeConstants.PIVOT_SLOT1_KD;
    pivotConfig.Slot1.kG = IntakeConstants.PIVOT_SLOT1_KG;
    pivotConfig.Slot1.GravityType = GravityTypeValue.Arm_Cosine;

    applyConfig(pivot, pivotConfig);
  }

  /** Phoenix config calls can fail transiently on a busy bus, so retry. */
  private static void applyConfig(TalonFX motor, TalonFXConfiguration config) {
    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < 5 && !status.isOK(); i++) {
      status = motor.getConfigurator().apply(config);
    }
    if (!status.isOK()) {
      System.err.println(
          "[Intake] Failed to configure TalonFX " + motor.getDeviceID() + ": " + status);
    }
  }

  private static double degreesToRotations(double degrees) {
    return degrees / 360.0;
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    StatusCode rollerStatus =
        BaseStatusSignal.refreshAll(
            rollerVelocity,
            rollerPosition,
            rollerVolts,
            rollerStatorCurrent,
            rollerSupplyCurrent,
            rollerTemp);
    StatusCode pivotStatus =
        BaseStatusSignal.refreshAll(
            pivotVelocity,
            pivotPosition,
            pivotVolts,
            pivotStatorCurrent,
            pivotSupplyCurrent,
            pivotTemp);

    inputs.rollerConnected = rollerStatus.isOK();
    inputs.rollerVelocityRPM = rollerVelocity.getValueAsDouble() * 60.0;
    inputs.rollerPositionRotations = rollerPosition.getValueAsDouble();
    inputs.rollerAppliedVolts = rollerVolts.getValueAsDouble();
    inputs.rollerStatorCurrentAmps = rollerStatorCurrent.getValueAsDouble();
    inputs.rollerSupplyCurrentAmps = rollerSupplyCurrent.getValueAsDouble();
    inputs.rollerTempCelsius = rollerTemp.getValueAsDouble();

    inputs.pivotConnected = pivotStatus.isOK();
    inputs.pivotVelocityRPM = pivotVelocity.getValueAsDouble() * 60.0;
    inputs.pivotPositionRotations = pivotPosition.getValueAsDouble();
    inputs.pivotAngleDegrees = inputs.pivotPositionRotations * 360.0;
    inputs.pivotAppliedVolts = pivotVolts.getValueAsDouble();
    inputs.pivotStatorCurrentAmps = pivotStatorCurrent.getValueAsDouble();
    inputs.pivotSupplyCurrentAmps = pivotSupplyCurrent.getValueAsDouble();
    inputs.pivotTempCelsius = pivotTemp.getValueAsDouble();

    inputs.beamBreakTripped =
        IntakeConstants.BEAM_BREAK_INVERTED ? !beamBreak.get() : beamBreak.get();
  }

  @Override
  public void setRollerVelocity(double rpm) {
    roller.setControl(rollerVelocityReq.withVelocity(rpm / 60.0));
  }

  @Override
  public void setRollerVoltage(double volts) {
    roller.setControl(rollerVoltageReq.withOutput(volts));
  }

  @Override
  public void stopRollers() {
    roller.setControl(neutral);
  }

  @Override
  public void setPivotAngle(double degrees, boolean useStiffSlot) {
    double rotations = degreesToRotations(degrees);
    if (!useStiffSlot) {
      pivot.setControl(pivotGentleReq.withPosition(rotations));
    } else if (IntakeConstants.PIVOT_SLOT1_USE_TORQUE_CURRENT) {
      pivot.setControl(pivotStiffTorqueReq.withPosition(rotations));
    } else {
      pivot.setControl(pivotStiffVoltageReq.withPosition(rotations));
    }
  }

  @Override
  public void setPivotVoltage(double volts) {
    pivot.setControl(pivotVoltageReq.withOutput(volts));
  }

  @Override
  public void stopPivot() {
    pivot.setControl(neutral);
  }

  @Override
  public void zeroPivot(double currentAngleDegrees) {
    pivot.setPosition(degreesToRotations(currentAngleDegrees));
  }

  @Override
  public void setPivotBrakeMode(boolean brake) {
    pivotConfig.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    pivot.getConfigurator().apply(pivotConfig.MotorOutput);
  }

  @Override
  public void setRollerGains(double kP, double kI, double kD, double kS, double kV) {
    rollerConfig.Slot0.kP = kP;
    rollerConfig.Slot0.kI = kI;
    rollerConfig.Slot0.kD = kD;
    rollerConfig.Slot0.kS = kS;
    rollerConfig.Slot0.kV = kV;
    roller.getConfigurator().apply(rollerConfig.Slot0);
  }

  @Override
  public void setPivotSlot0Gains(double kP, double kI, double kD, double kG) {
    pivotConfig.Slot0.kP = kP;
    pivotConfig.Slot0.kI = kI;
    pivotConfig.Slot0.kD = kD;
    pivotConfig.Slot0.kG = kG;
    pivot.getConfigurator().apply(pivotConfig.Slot0);
  }

  @Override
  public void setPivotSlot1Gains(double kP, double kI, double kD, double kG) {
    pivotConfig.Slot1.kP = kP;
    pivotConfig.Slot1.kI = kI;
    pivotConfig.Slot1.kD = kD;
    pivotConfig.Slot1.kG = kG;
    pivot.getConfigurator().apply(pivotConfig.Slot1);
  }
}
