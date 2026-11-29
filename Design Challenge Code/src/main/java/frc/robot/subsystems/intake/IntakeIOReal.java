package frc.robot.subsystems.intake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DigitalInput;
import java.util.function.Supplier;

/** Real hardware: one Kraken (X44 or X60) on a TalonFX plus a beam break on a DIO port. */
public class IntakeIOReal implements IntakeIO {
  private final TalonFX motor;
  private final DigitalInput beamBreak = new DigitalInput(IntakeConstants.beamBreakDioPort);

  // FOC is disabled so the code works without a Phoenix Pro license on the motor.
  private final VelocityVoltage velocityRequest =
      new VelocityVoltage(0.0).withSlot(0).withEnableFOC(false);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final StatusSignal<AngularVelocity> velocity;
  private final StatusSignal<Angle> position;
  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> supplyCurrent;
  private final StatusSignal<Current> statorCurrent;
  private final StatusSignal<Temperature> temperature;

  private final Debouncer connectedDebouncer = new Debouncer(0.5);

  public IntakeIOReal() {
    motor = new TalonFX(IntakeConstants.motorCanId, new CANBus(IntakeConstants.canBusName));

    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode =
        IntakeConstants.brakeWhenStopped ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    config.MotorOutput.Inverted =
        IntakeConstants.motorInverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    // Report position and velocity at the intake shaft instead of at the motor.
    config.Feedback.SensorToMechanismRatio = IntakeConstants.motorToShaftReduction;
    config.CurrentLimits.StatorCurrentLimit = IntakeConstants.statorCurrentLimitAmps.get();
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = IntakeConstants.supplyCurrentLimitAmps.get();
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kP = IntakeConstants.kP.get();
    config.Slot0.kD = IntakeConstants.kD.get();
    config.Slot0.kS = IntakeConstants.kS.get();
    config.Slot0.kV = IntakeConstants.kV.get();
    tryUntilOk(5, () -> motor.getConfigurator().apply(config, 0.25));

    velocity = motor.getVelocity();
    position = motor.getPosition();
    appliedVolts = motor.getMotorVoltage();
    supplyCurrent = motor.getSupplyCurrent();
    statorCurrent = motor.getStatorCurrent();
    temperature = motor.getDeviceTemp();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, velocity, position, appliedVolts, supplyCurrent, statorCurrent, temperature);
    motor.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    StatusCode status =
        BaseStatusSignal.refreshAll(
            velocity, position, appliedVolts, supplyCurrent, statorCurrent, temperature);
    inputs.motorConnected = connectedDebouncer.calculate(status.isOK());
    inputs.velocityRPM = velocity.getValueAsDouble() * 60.0;
    inputs.positionRotations = position.getValueAsDouble();
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
    inputs.tempCelsius = temperature.getValueAsDouble();

    boolean rawReading = beamBreak.get();
    inputs.beamBroken = IntakeConstants.beamBreakActiveLow ? !rawReading : rawReading;
  }

  @Override
  public void setVelocityRPM(double rpm) {
    motor.setControl(velocityRequest.withVelocity(rpm / 60.0));
  }

  @Override
  public void stop() {
    motor.setControl(neutralRequest);
  }

  @Override
  public void setPID(double kP, double kD, double kS, double kV) {
    Slot0Configs slot0 = new Slot0Configs();
    slot0.kP = kP;
    slot0.kD = kD;
    slot0.kS = kS;
    slot0.kV = kV;
    tryUntilOk(5, () -> motor.getConfigurator().apply(slot0, 0.25));
  }

  @Override
  public void setCurrentLimits(double statorAmps, double supplyAmps) {
    CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
    limits.StatorCurrentLimit = statorAmps;
    limits.StatorCurrentLimitEnable = true;
    limits.SupplyCurrentLimit = supplyAmps;
    limits.SupplyCurrentLimitEnable = true;
    tryUntilOk(5, () -> motor.getConfigurator().apply(limits, 0.25));
  }

  /** Retries a Phoenix config call a few times, since CAN traffic can drop a request. */
  private static void tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
    for (int i = 0; i < maxAttempts; i++) {
      StatusCode error = command.get();
      if (error.isOK()) break;
    }
  }
}
