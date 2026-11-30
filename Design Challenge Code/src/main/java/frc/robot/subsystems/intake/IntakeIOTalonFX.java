package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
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

/** Real intake hardware: one Kraken X44 on a TalonFX, using its built-in encoder. */
public class IntakeIOTalonFX implements IntakeIO {
  private final TalonFX talon = new TalonFX(CAN_ID, new CANBus(CAN_BUS));
  private final TalonFXConfiguration config = new TalonFXConfiguration();

  private final StatusSignal<AngularVelocity> velocity = talon.getVelocity();
  private final StatusSignal<Angle> position = talon.getPosition();
  private final StatusSignal<Voltage> appliedVolts = talon.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = talon.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = talon.getSupplyCurrent();
  private final StatusSignal<Temperature> temp = talon.getDeviceTemp();

  private final VelocityVoltage velocityRequest = new VelocityVoltage(0.0).withSlot(0);
  private final VoltageOut voltageRequest = new VoltageOut(0.0);
  private final NeutralOut neutralRequest = new NeutralOut();

  public IntakeIOTalonFX() {
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted =
        INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;

    config.CurrentLimits.StatorCurrentLimit = STATOR_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;

    // Velocity and position are reported in roller rotations, not motor rotations.
    config.Feedback.SensorToMechanismRatio = GEAR_RATIO;

    config.Slot0.kP = KP;
    config.Slot0.kI = KI;
    config.Slot0.kD = KD;
    config.Slot0.kS = KS;
    config.Slot0.kV = KV;

    for (int i = 0; i < 5; i++) {
      if (talon.getConfigurator().apply(config, 0.25).isOK()) break;
    }

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, velocity, position, appliedVolts, statorCurrent, supplyCurrent, temp);
    talon.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    StatusCode status =
        BaseStatusSignal.refreshAll(
            velocity, position, appliedVolts, statorCurrent, supplyCurrent, temp);

    inputs.motorConnected = status.isOK();
    inputs.velocityRPM = velocity.getValueAsDouble() * 60.0;
    inputs.positionRotations = position.getValueAsDouble();
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.tempCelsius = temp.getValueAsDouble();
  }

  @Override
  public void setVelocity(double rpm) {
    talon.setControl(velocityRequest.withVelocity(rpm / 60.0));
  }

  @Override
  public void setVoltage(double volts) {
    talon.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void stop() {
    talon.setControl(neutralRequest);
  }

  @Override
  public void setPID(double kP, double kI, double kD, double kS, double kV) {
    Slot0Configs slot0 = config.Slot0;
    slot0.kP = kP;
    slot0.kI = kI;
    slot0.kD = kD;
    slot0.kS = kS;
    slot0.kV = kV;
    talon.getConfigurator().apply(slot0);
  }
}
