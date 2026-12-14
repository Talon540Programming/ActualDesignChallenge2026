package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import org.littletonrobotics.junction.Logger;

/**
 * Real intake hardware: one Kraken X44 on a TalonFX, using its built-in encoder.
 *
 * <p>No Phoenix Pro license, so nothing here may use Pro-only features (FOC, fused CANcoder, etc.).
 * Using one without a license makes the motor refuse to run and sets Fault_UnlicensedFeatureInUse.
 */
public class IntakeIOTalonFX implements IntakeIO {
  private final TalonFX talon = new TalonFX(CAN_ID, new CANBus(CAN_BUS));

  private final StatusSignal<AngularVelocity> velocity = talon.getVelocity();
  private final StatusSignal<Angle> position = talon.getPosition();
  private final StatusSignal<Voltage> appliedVolts = talon.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = talon.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = talon.getSupplyCurrent();
  private final StatusSignal<Temperature> temp = talon.getDeviceTemp();
  private final StatusSignal<Voltage> supplyVoltage = talon.getSupplyVoltage();
  private final StatusSignal<AngularVelocity> rotorVelocity = talon.getRotorVelocity();
  private final StatusSignal<Boolean> statorLimitFault = talon.getFault_StatorCurrLimit();

  private final StatusSignal<Boolean> hardwareFault = talon.getFault_Hardware();
  private final StatusSignal<Boolean> overTempFault = talon.getFault_DeviceTemp();
  private final StatusSignal<Boolean> undervoltageFault = talon.getFault_Undervoltage();
  private final StatusSignal<Boolean> bootDuringEnableFault = talon.getFault_BootDuringEnable();
  private final StatusSignal<Boolean> unlicensedFeatureFault =
      talon.getFault_UnlicensedFeatureInUse();

  /** Signals graphed during a run. */
  private final BaseStatusSignal[] fastSignals = {
    velocity,
    position,
    appliedVolts,
    statorCurrent,
    supplyCurrent,
    temp,
    supplyVoltage,
    rotorVelocity,
    statorLimitFault
  };

  /** Faults change rarely, so they update slower to save CAN bandwidth. */
  private final BaseStatusSignal[] faultSignals = {
    hardwareFault, overTempFault, undervoltageFault, bootDuringEnableFault, unlicensedFeatureFault
  };

  // FOC is on by default in Phoenix 6 and needs Phoenix Pro, so it must be turned off.
  private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(false);
  private final NeutralOut neutralRequest = new NeutralOut();

  /** Kept so a new stator limit can be applied without resetting the other current-limit fields. */
  private final CurrentLimitsConfigs currentLimits;

  // Shown in Elastic's Alerts widget (/SmartDashboard/Alerts).
  private final Alert configFailedAlert =
      new Alert("Intake motor config failed to apply", AlertType.kError);

  public IntakeIOTalonFX() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted =
        INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;

    config.CurrentLimits.StatorCurrentLimit = STATOR_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;

    // Velocity and position are reported in roller rotations, not motor rotations.
    config.Feedback.SensorToMechanismRatio = GEAR_RATIO;

    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < CONFIG_ATTEMPTS; i++) {
      status = talon.getConfigurator().apply(config, CONFIG_TIMEOUT_SECS);
      if (status.isOK()) break;
    }
    reportConfigStatus("startup", status);
    currentLimits = config.CurrentLimits;

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, fastSignals);
    BaseStatusSignal.setUpdateFrequencyForAll(4.0, faultSignals);
    talon.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    StatusCode fastStatus = BaseStatusSignal.refreshAll(fastSignals);
    StatusCode faultStatus = BaseStatusSignal.refreshAll(faultSignals);

    inputs.motorConnected = fastStatus.isOK() && faultStatus.isOK();
    inputs.velocityRPM = velocity.getValueAsDouble() * 60.0;
    inputs.positionRotations = position.getValueAsDouble();
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.tempCelsius = temp.getValueAsDouble();
    inputs.supplyVolts = supplyVoltage.getValueAsDouble();
    // Rotor velocity isn't scaled by SensorToMechanismRatio, so this is the motor's own speed.
    inputs.motorVelocityRPM = rotorVelocity.getValueAsDouble() * 60.0;
    inputs.statorLimitActive = statorLimitFault.getValue();

    inputs.hardwareFault = hardwareFault.getValue();
    inputs.overTempFault = overTempFault.getValue();
    inputs.undervoltageFault = undervoltageFault.getValue();
    inputs.bootDuringEnableFault = bootDuringEnableFault.getValue();
    inputs.unlicensedFeatureFault = unlicensedFeatureFault.getValue();
  }

  @Override
  public void setVoltage(double volts) {
    talon.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void stop() {
    // Neutral output with brake mode configured, so the ball doesn't roll back out.
    talon.setControl(neutralRequest);
  }

  @Override
  public void setCurrentLimit(double amps) {
    currentLimits.StatorCurrentLimit = amps;
    reportConfigStatus("current limit", talon.getConfigurator().apply(currentLimits));
  }

  /**
   * Logs the result of a config apply and raises an alert if it failed, so a wrong CAN ID or an
   * unplugged motor doesn't fail silently. On failure the motor keeps whatever config it had before.
   */
  private void reportConfigStatus(String what, StatusCode status) {
    Logger.recordOutput("Intake/ConfigStatus", status.getName());
    if (status.isOK()) {
      configFailedAlert.set(false);
      return;
    }
    String message =
        "Intake motor (CAN ID "
            + CAN_ID
            + ", bus "
            + CAN_BUS
            + ") "
            + what
            + " config failed: "
            + status.getName()
            + " - "
            + status.getDescription();
    DriverStation.reportError(message, false);
    configFailedAlert.setText(message);
    configFailedAlert.set(true);
  }
}
