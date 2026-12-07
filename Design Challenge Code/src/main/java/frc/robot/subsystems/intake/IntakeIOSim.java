package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

/**
 * Physics sim of the rollers as a flywheel, driven by the commanded open-loop voltage. Models the
 * stator current limit and brake mode so the current graphs look like the real TalonFX's.
 */
public class IntakeIOSim implements IntakeIO {
  private final FlywheelSim sim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(MOTOR, ROLLER_MOI_KG_M2, GEAR_RATIO), MOTOR);

  private double commandedVolts = 0.0;
  private boolean neutral = true;
  private double currentLimitAmps = STATOR_CURRENT_LIMIT_AMPS;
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
    // The football drags on the rollers only while they spin inward and it is still on its way in.
    double loadTorqueNm = 0.0;
    if (footballWaiting && sim.getAngularVelocityRPM() > SIM_FOOTBALL_ENGAGE_RPM) {
      loadTorqueNm = SIM_FOOTBALL_LOAD_TORQUE_NM;
      footballTransitSecs += Constants.loopPeriodSecs;
      if (footballTransitSecs >= SIM_FOOTBALL_TRANSIT_SECONDS) {
        footballWaiting = false;
      }
    }

    // Stator current from the motor's back-EMF, capped at the limit the way the TalonFX does by
    // lowering its output. Neutral is brake: the windings are shorted (0 V), so the spinning motor
    // pushes a negative braking current. Whether the real TalonFX also caps braking current hasn't
    // been checked on the robot; here it is capped too.
    double backEmfVolts =
        sim.getAngularVelocityRadPerSec() * GEAR_RATIO / MOTOR.KvRadPerSecPerVolt;
    double targetVolts = neutral ? 0.0 : commandedVolts;
    double unlimitedAmps = (targetVolts - backEmfVolts) / MOTOR.rOhms;
    boolean limitActive = Math.abs(unlimitedAmps) > currentLimitAmps;
    double statorAmps = MathUtil.clamp(unlimitedAmps, -currentLimitAmps, currentLimitAmps);
    double effectiveVolts = backEmfVolts + statorAmps * MOTOR.rOhms;

    // FlywheelSim has no load-torque input, so subtract the voltage the motor spends holding the
    // load. The stator current above already includes the load.
    double loadAmps = loadTorqueNm / (MOTOR.KtNMPerAmp * GEAR_RATIO);
    sim.setInputVoltage(effectiveVolts - loadAmps * MOTOR.rOhms);
    sim.update(Constants.loopPeriodSecs);

    double newVelocityRpm = sim.getAngularVelocityRPM();
    positionRotations += newVelocityRpm / 60.0 * Constants.loopPeriodSecs;
    double batteryVolts = RobotController.getBatteryVoltage();

    inputs.motorConnected = true;
    inputs.velocityRPM = newVelocityRpm;
    inputs.positionRotations = positionRotations;
    // Like the TalonFX: 0 V in neutral, and below the request while current limiting.
    inputs.appliedVolts = neutral ? 0.0 : effectiveVolts;
    inputs.statorCurrentAmps = statorAmps;
    // Braking current circulates in the motor, so it draws nothing from the battery.
    inputs.supplyCurrentAmps = neutral ? 0.0 : statorAmps * effectiveVolts / batteryVolts;
    inputs.tempCelsius = 25.0;
    inputs.supplyVolts = batteryVolts;
    inputs.motorVelocityRPM = newVelocityRpm * GEAR_RATIO;
    inputs.statorLimitActive = limitActive;
    // The sim has no motor faults; they stay false.

    Logger.recordOutput("Intake/Sim/FootballWaiting", footballWaiting);
    Logger.recordOutput("Intake/Sim/FootballLoadNm", loadTorqueNm);
  }

  @Override
  public void setVoltage(double volts) {
    neutral = false;
    commandedVolts = MathUtil.clamp(volts, -12.0, 12.0);
  }

  @Override
  public void stop() {
    neutral = true;
    commandedVolts = 0.0;
  }

  @Override
  public void setCurrentLimit(double amps) {
    currentLimitAmps = amps;
  }
}
