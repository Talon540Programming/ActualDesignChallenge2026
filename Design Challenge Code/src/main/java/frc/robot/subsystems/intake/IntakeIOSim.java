package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

/**
 * Physics sim of the rollers as a flywheel. The velocity loop runs here with the same gains and
 * units as the TalonFX's Slot0 (volts per roller rotation/second), so tuned values carry over.
 */
public class IntakeIOSim implements IntakeIO {
  private final FlywheelSim sim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(MOTOR, ROLLER_MOI_KG_M2, GEAR_RATIO), MOTOR);

  private final PIDController pid = new PIDController(KP, KI, KD, Constants.loopPeriodSecs);
  private double kS = KS;
  private double kV = KV;

  private boolean closedLoop = false;
  private double setpointRps = 0.0;
  private double appliedVolts = 0.0;
  private double positionRotations = 0.0;

  private boolean footballWaiting = false;
  private double footballTransitSecs = 0.0;

  /** Puts a simulated football in the platform pocket, ready to be pulled in by the rollers. */
  public void placeFootball() {
    footballWaiting = true;
    footballTransitSecs = 0.0;
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    double velocityRps = sim.getAngularVelocityRPM() / 60.0;

    if (closedLoop) {
      appliedVolts =
          pid.calculate(velocityRps, setpointRps)
              + kS * Math.signum(setpointRps)
              + kV * setpointRps;
    }
    appliedVolts = MathUtil.clamp(appliedVolts, -12.0, 12.0);

    // The football drags on the rollers only while they spin inward and it is still on its way in.
    double loadTorqueNm = 0.0;
    if (footballWaiting && velocityRps * 60.0 > SIM_FOOTBALL_ENGAGE_RPM) {
      loadTorqueNm = SIM_FOOTBALL_LOAD_TORQUE_NM;
      footballTransitSecs += Constants.loopPeriodSecs;
      if (footballTransitSecs >= SIM_FOOTBALL_TRANSIT_SECONDS) {
        footballWaiting = false;
      }
    }

    // FlywheelSim has no load-torque input, so subtract the voltage the motor spends holding the
    // load. The motor current below still includes the load.
    double loadAmps = loadTorqueNm / (MOTOR.KtNMPerAmp * GEAR_RATIO);
    sim.setInputVoltage(appliedVolts - loadAmps * MOTOR.rOhms);
    sim.update(Constants.loopPeriodSecs);

    double newVelocityRpm = sim.getAngularVelocityRPM();
    positionRotations += newVelocityRpm / 60.0 * Constants.loopPeriodSecs;
    double currentAmps =
        Math.abs(MOTOR.getCurrent(sim.getAngularVelocityRadPerSec() * GEAR_RATIO, appliedVolts));

    inputs.motorConnected = true;
    inputs.velocityRPM = newVelocityRpm;
    inputs.positionRotations = positionRotations;
    inputs.appliedVolts = appliedVolts;
    inputs.statorCurrentAmps = currentAmps;
    inputs.supplyCurrentAmps = Math.abs(currentAmps * appliedVolts / 12.0);
    inputs.tempCelsius = 25.0;

    Logger.recordOutput("Intake/Sim/FootballWaiting", footballWaiting);
    Logger.recordOutput("Intake/Sim/FootballLoadNm", loadTorqueNm);
  }

  @Override
  public void setVelocity(double rpm) {
    closedLoop = true;
    setpointRps = rpm / 60.0;
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVolts = volts;
  }

  @Override
  public void stop() {
    // Brake mode isn't modeled; the rollers coast down under the flywheel model.
    setVoltage(0.0);
    pid.reset();
  }

  @Override
  public void setPID(double kP, double kI, double kD, double kS, double kV) {
    pid.setPID(kP, kI, kD);
    this.kS = kS;
    this.kV = kV;
  }
}
