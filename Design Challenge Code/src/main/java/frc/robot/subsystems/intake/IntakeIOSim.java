package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * Simulated IntakeIO using a physics model of a Kraken X60.
 *
 * <p>Turn on /Intake/Sim/Jam in Elastic to stall the roller, like a game piece getting stuck. While
 * running forward the speed drops to 0 and the current climbs to the stator limit, so jam detection
 * can be tested. Reversing still spins freely, so the unjam shows up on the graph.
 */
public class IntakeIOSim implements IntakeIO {
  private static final double LOOP_PERIOD_SEC = 0.02;
  private static final double MAX_VOLTS = 12.0;

  private final DCMotor gearbox = DCMotor.getKrakenX60(1);
  private final DCMotorSim motorSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(gearbox, IntakeConstants.SIM_MOI_KG_M2, 1.0),
          gearbox);

  // Elastic toggle that stalls the roller
  private final LoggedNetworkBoolean jamToggle =
      new LoggedNetworkBoolean("/Intake/Sim/Jam", false);

  private double appliedVolts = 0.0;

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    // A stuck game piece blocks pulling it in, but reversing can still push it back out.
    // So the fake jam only stalls the roller while it is driven forward.
    boolean jammed = jamToggle.get() && appliedVolts > 0.0;

    motorSim.setInputVoltage(appliedVolts);
    motorSim.update(LOOP_PERIOD_SEC);
    if (jammed) {
      // Hold the roller still, keeping its position
      motorSim.setState(motorSim.getAngularPositionRad(), 0.0);
    }

    // Stator current from the motor model, capped at the limit the TalonFX would enforce
    double speedRadPerSec =
        Units.rotationsPerMinuteToRadiansPerSecond(motorSim.getAngularVelocityRPM());
    double statorAmps = gearbox.getCurrent(speedRadPerSec, appliedVolts);

    inputs.connected = true;
    inputs.velocityRPM = motorSim.getAngularVelocityRPM();
    inputs.positionRotations = motorSim.getAngularPositionRotations();
    inputs.appliedVolts = appliedVolts;
    inputs.statorCurrentAmps =
        MathUtil.clamp(
            statorAmps,
            -IntakeConstants.STATOR_CURRENT_LIMIT_AMPS,
            IntakeConstants.STATOR_CURRENT_LIMIT_AMPS);
    inputs.temperatureCelsius = 25.0;
  }

  @Override
  public void setVoltage(double volts) {
    appliedVolts = MathUtil.clamp(volts, -MAX_VOLTS, MAX_VOLTS);
  }

  @Override
  public void stop() {
    // Coast: no voltage, the roller spins down on its own
    appliedVolts = 0.0;
  }
}
