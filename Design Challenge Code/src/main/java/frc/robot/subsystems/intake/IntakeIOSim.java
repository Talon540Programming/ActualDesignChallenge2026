package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * Physics simulation of the intake rollers plus a very simple ball model.
 *
 * <p>The ball model: {@code ballProgress} runs from 0 (ball at the wall) to 1 (ball fully inside).
 * Rollers spinning in move it in, rollers spinning out move it back. The beam break reads blocked
 * once the ball reaches {@link IntakeConstants#simBeamBreakProgress}. Toggle "Sim/Intake/BallAtWall"
 * in NetworkTables to simulate a missing ball (a failed intake).
 */
public class IntakeIOSim implements IntakeIO {
  // The X60 model is used for both Krakens; the X44 is slightly weaker but close enough for sim.
  private static final DCMotor gearbox = DCMotor.getKrakenX60(1);

  private final DCMotorSim sim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(
              gearbox, IntakeConstants.simMomentOfInertia, IntakeConstants.motorToShaftReduction),
          gearbox);

  private final PIDController pid = new PIDController(0.0, 0.0, 0.0);
  private double kS = 0.0;
  private double kV = 0.0;

  private boolean closedLoop = false;
  private double setpointRps = 0.0;
  private double appliedVolts = 0.0;

  private double ballProgress = 0.0;
  private final LoggedNetworkBoolean ballAtWall =
      new LoggedNetworkBoolean("Sim/Intake/BallAtWall", true);

  public IntakeIOSim() {
    setPID(
        IntakeConstants.kP.get(),
        IntakeConstants.kD.get(),
        IntakeConstants.kS.get(),
        IntakeConstants.kV.get());
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    double rps = sim.getAngularVelocityRadPerSec() / (2.0 * Math.PI);

    // Velocity controller, mirroring what the TalonFX does on the real robot.
    if (closedLoop) {
      appliedVolts = pid.calculate(rps, setpointRps) + kS * Math.signum(setpointRps) + kV * setpointRps;
    } else {
      appliedVolts = 0.0;
    }
    appliedVolts = MathUtil.clamp(appliedVolts, -12.0, 12.0);
    sim.setInputVoltage(appliedVolts);
    sim.update(Constants.loopPeriodSecs);

    // Ball model. The ball only moves while the motor is actively driving the rollers. If it is not
    // gripped (the beam has not tripped yet) and the rollers stop, it slides back down to the pegs.
    rps = sim.getAngularVelocityRadPerSec() / (2.0 * Math.PI);
    boolean driven = closedLoop && Math.abs(rps) > IntakeConstants.simMinWheelRps;
    double travelStep = Constants.loopPeriodSecs / IntakeConstants.simBallTravelSeconds.get();
    boolean ballSecured = ballProgress >= IntakeConstants.simBeamBreakProgress;
    if (driven && rps > 0.0) {
      if (ballAtWall.get() || ballProgress > 0.0) {
        ballProgress = Math.min(1.0, ballProgress + travelStep);
      }
    } else if (driven) {
      ballProgress = Math.max(0.0, ballProgress - travelStep);
    } else if (!ballSecured) {
      ballProgress =
          Math.max(
              0.0,
              ballProgress - Constants.loopPeriodSecs / IntakeConstants.simBallFallSeconds.get());
    }
    Logger.recordOutput("Intake/Sim/BallProgress", ballProgress);

    inputs.motorConnected = true;
    inputs.velocityRPM = rps * 60.0;
    inputs.positionRotations = sim.getAngularPositionRotations();
    inputs.appliedVolts = appliedVolts;
    inputs.supplyCurrentAmps = Math.abs(sim.getCurrentDrawAmps());
    inputs.statorCurrentAmps = Math.abs(sim.getCurrentDrawAmps());
    inputs.tempCelsius = 0.0;
    inputs.beamBroken = ballProgress >= IntakeConstants.simBeamBreakProgress;
  }

  @Override
  public void setVelocityRPM(double rpm) {
    closedLoop = true;
    setpointRps = rpm / 60.0;
  }

  @Override
  public void stop() {
    closedLoop = false;
    setpointRps = 0.0;
  }

  @Override
  public void setPID(double kP, double kD, double kS, double kV) {
    pid.setPID(kP, 0.0, kD);
    this.kS = kS;
    this.kV = kV;
  }
}
