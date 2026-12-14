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
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

/**
 * One Kraken X60 on Phoenix 6, driving the rollers and both guide plates.
 *
 * <p>No ball sensor and no pivot: the subsystem detects the football from roller RPM and applied
 * voltage, both of which are in the inputs below.
 */
public class IntakeIOReal implements IntakeIO {
  private static final CANBus CAN_BUS = new CANBus(IntakeConstants.CAN_BUS_NAME);

  private final TalonFX roller = new TalonFX(IntakeConstants.ROLLER_CAN_ID, CAN_BUS);

  private final TalonFXConfiguration rollerConfig = new TalonFXConfiguration();

  // Control requests, allocated once and mutated in place (Phoenix 6 best practice).
  private final VelocityVoltage rollerVelocityReq = new VelocityVoltage(0.0).withSlot(0);
  private final VoltageOut rollerVoltageReq = new VoltageOut(0.0);
  private final NeutralOut neutral = new NeutralOut();

  // Roller signals: in ROLLER-SHAFT units thanks to Feedback.SensorToMechanismRatio.
  private final StatusSignal<AngularVelocity> rollerVelocity = roller.getVelocity();
  private final StatusSignal<Angle> rollerPosition = roller.getPosition();
  private final StatusSignal<Voltage> rollerVolts = roller.getMotorVoltage();
  private final StatusSignal<Current> rollerStatorCurrent = roller.getStatorCurrent();
  private final StatusSignal<Current> rollerSupplyCurrent = roller.getSupplyCurrent();
  private final StatusSignal<Temperature> rollerTemp = roller.getDeviceTemp();

  public IntakeIOReal() {
    configureRoller();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        rollerVelocity,
        rollerPosition,
        rollerVolts,
        rollerStatorCurrent,
        rollerSupplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(4.0, rollerTemp);
    roller.optimizeBusUtilization();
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

    inputs.rollerConnected = rollerStatus.isOK();
    inputs.rollerVelocityRPM = rollerVelocity.getValueAsDouble() * 60.0;
    inputs.rollerPositionRotations = rollerPosition.getValueAsDouble();
    inputs.rollerAppliedVolts = rollerVolts.getValueAsDouble();
    inputs.rollerStatorCurrentAmps = rollerStatorCurrent.getValueAsDouble();
    inputs.rollerSupplyCurrentAmps = rollerSupplyCurrent.getValueAsDouble();
    inputs.rollerTempCelsius = rollerTemp.getValueAsDouble();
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
  public void setRollerGains(double kP, double kI, double kD, double kS, double kV) {
    rollerConfig.Slot0.kP = kP;
    rollerConfig.Slot0.kI = kI;
    rollerConfig.Slot0.kD = kD;
    rollerConfig.Slot0.kS = kS;
    rollerConfig.Slot0.kV = kV;
    roller.getConfigurator().apply(rollerConfig.Slot0);
  }
}
