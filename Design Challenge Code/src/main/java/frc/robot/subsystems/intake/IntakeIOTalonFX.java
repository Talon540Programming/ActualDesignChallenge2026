package frc.robot.subsystems.intake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

/** Real hardware implementation of IntakeIO using a Kraken X60 (TalonFX) with Phoenix 6. */
public class IntakeIOTalonFX implements IntakeIO {
  private static final double SECONDS_PER_MINUTE = 60.0;

  private final TalonFX motor = new TalonFX(IntakeConstants.MOTOR_CAN_ID);

  // Control requests are created once and reused every loop
  private final VoltageOut voltageRequest = new VoltageOut(0.0);
  private final NeutralOut neutralRequest = new NeutralOut();

  // Status signals we read every loop
  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Angle> position = motor.getPosition();
  private final StatusSignal<Voltage> appliedVolts = motor.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
  private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();

  public IntakeIOTalonFX() {
    // ----- Motor configuration -----
    TalonFXConfiguration config = new TalonFXConfiguration();

    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.MotorOutput.Inverted =
        IntakeConstants.MOTOR_INVERTED
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;

    config.CurrentLimits.StatorCurrentLimit = IntakeConstants.STATOR_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = IntakeConstants.SUPPLY_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;

    motor.getConfigurator().apply(config);

    // ----- Signal update rates -----
    BaseStatusSignal.setUpdateFrequencyForAll(
        IntakeConstants.SIGNAL_UPDATE_HZ,
        velocity,
        position,
        appliedVolts,
        statorCurrent,
        temperature);
    motor.optimizeBusUtilization(); // turn off signals we don't use to save CAN bandwidth
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    // refreshAll returns OK only if every signal was received, so it doubles as a connection check
    inputs.connected =
        BaseStatusSignal.refreshAll(velocity, position, appliedVolts, statorCurrent, temperature)
            .isOK();

    // Phoenix 6 reports velocity in rotations per second, so convert to RPM
    inputs.velocityRPM = velocity.getValueAsDouble() * SECONDS_PER_MINUTE;
    inputs.positionRotations = position.getValueAsDouble();
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
    inputs.temperatureCelsius = temperature.getValueAsDouble();
  }

  @Override
  public void setVoltage(double volts) {
    // VoltageOut compensates for battery sag, so 9 V is 9 V on a full or tired battery
    motor.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void stop() {
    motor.setControl(neutralRequest);
  }
}
