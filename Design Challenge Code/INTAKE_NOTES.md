# Intake Subsystem: Setup, Testing, and Notes

Code lives in `src/main/java/frc/robot/subsystems/intake/`:

| File | Role |
| --- | --- |
| `IntakeSubsystem.java` | Logic: intake / eject / hold state, `hasBall`, tunable updates, command |
| `IntakeIO.java` | Interface plus `IntakeIOInputs` (logged by AdvantageKit) |
| `IntakeIOReal.java` | Kraken on a TalonFX (Phoenix 6) plus beam break on a DIO port |
| `IntakeIOSim.java` | Physics sim of the rollers plus a simple ball model |
| `IntakeConstants.java` | Hardware constants and all `LoggedTunableNumber`s |

Also added or changed: `util/LoggedTunableNumber.java`, `Constants.java` (run mode and
`tuningMode`), `Robot.java` (now a `LoggedRobot` with logger setup), `RobotContainer.java`
(intake wiring and button binding), and `build.gradle` (AdvantageKit annotation processor).

This code has not been compiled yet. Expect to fix a small API mismatch or two on the first build.

## 1. One-time setup (do this before building)

1. In VS Code run **WPILib: Manage Vendor Libraries > Install new libraries (online)** and
   install both of these URLs:
   - `https://github.com/Mechanical-Advantage/AdvantageKit/releases/latest/download/AdvantageKit.json`
   - `https://maven.ctr-electronics.com/release/com/ctre/phoenix6/latest/Phoenix6-frc2026-latest.json`
2. The AdvantageKit release notes name the WPILib version it targets. It must match the GradleRIO
   version at the top of `build.gradle` (currently 2026.2.1).
3. Build: **WPILib: Build Robot Code** (or `./gradlew build`).
4. Fill in the TODOs in `IntakeConstants.java`: `motorCanId`, `beamBreakDioPort`,
   `motorToShaftReduction`, and check `beamBreakActiveLow` and `motorInverted` on the robot.
5. The activation button is a placeholder (right bumper) in `RobotContainer.configureBindings()`.

## 2. Test in simulation with AdvantageScope

1. Run **WPILib: Simulate Robot Code** and tick **Sim GUI** (and Driver Station if offered).
2. In the Sim GUI, plug an Xbox controller (or a mapped keyboard) into joystick 0, then set the
   robot to **Teleop** and enable it.
3. Open AdvantageScope and choose **File > Connect to Simulator**.
4. Add a **Line Graph** tab with:
   - `Intake/VelocityRPM` and `Intake/SetpointRPM` (the first should chase the second)
   - `Intake/AppliedVolts`
   - `Intake/BeamBroken` and `Intake/HasBall` (as booleans)
   - `Intake/Sim/BallProgress` (0 = at wall, 1 = fully inside)
   - `Intake/Goal` as text
5. Test cases:
   - **Normal intake:** hold the button. The goal goes to `INTAKE`, RPM ramps up, `BallProgress`
     rises, the beam trips at 0.8, the motor stops, and `HasBall` goes true. Keep holding: it
     stays stopped. Release.
   - **Eject:** press the button again. A quick tap is enough, since an eject always runs to
     completion once started. The goal goes to `EJECT` and RPM goes negative. The beam clears, the
     motor runs `EjectExtraSeconds` longer, then stops and `HasBall` goes false.
   - **Failed intake:** set `Sim/Intake/BallAtWall` to false (NetworkTables, under
     `/SmartDashboard`). Hold the button. The motor spins and never stops until you release.
   - **Tuning:** edit `Tuning/Intake/kP`, `kV`, `IntakeRPM`, and so on, in Elastic or the
     AdvantageScope NetworkTables tab while it runs. The change takes effect immediately.
6. **Elastic:** connect to the sim, then add numeric widgets for the entries under `Tuning/Intake`
   and a boolean widget for `Intake/HasBall`.
7. **Replay (optional):** set `simMode = Mode.REPLAY` in `Constants.java`, then run the sim. It
   prompts for a `.wpilog`. Revert to `Mode.SIM` for normal simulation.

## 3. Test on the real robot

1. Phoenix Tuner X: connect to the roboRIO, find the Kraken, set its **CAN ID** to match
   `motorCanId`, update firmware, and confirm it appears with no faults. If it is on a CANivore,
   set `canBusName` to the CANivore's name.
2. Wheels off the ball, robot on blocks, then enable in **Teleop** and watch `Intake/MotorConnected`.
3. **Direction:** hold the button with no ball. The rollers must spin so the compliant wheels
   pull inward. If not, flip `motorInverted`.
4. **Beam break polarity:** watch `Intake/BeamBroken` while blocking and unblocking the beam by
   hand. If it is inverted, flip `beamBreakActiveLow`.
5. **Tune in this order** (edit values live, then copy them into `IntakeConstants.java`):
   1. `kV` first: graph `VelocityRPM` against `SetpointRPM` and raise `kV` until steady speed
      matches the setpoint with `kP` near zero.
   2. `kP` next: raise it until the speed settles quickly without oscillating. Leave `kD` at 0
      unless it oscillates. `kS` only if the rollers stall at low speeds.
   3. `IntakeRPM` and `EjectRPM`: find the lowest speed that grips and pulls reliably.
   4. `EjectExtraSeconds`: long enough to clear the ball, no longer.
   5. Current limits: lower them until a jam is harmless but a normal intake still works.
6. Test with the ball on the pegs, then test a miss (no ball) to confirm that releasing stops it.
7. If you use the CANcoder: it is not needed for this roller intake, which uses the Kraken's built-in
   encoder. Skip it unless a mechanism like a pivot gets added.

## 4. Suggested improvements

- **Current-based ball detection as a backup.** Stator current spikes while the ball is gripped.
  It covers a failed or misaligned beam break, at the cost of more tuning.
- **Intake timeout.** Stop after N seconds even if the button is held, to protect the motor when
  nothing is in range. The default behavior follows your spec (runs until released).
- **A hold-torque or low-speed hold** while a ball is held, if it slips during driving. Costs
  battery and heat.
- **Rumble the controller on pickup** using `hasBallTrigger()`. It's almost free.
- **Full state machine** (IDLE, INTAKING, HOLDING, EJECTING) if the intake needs to coordinate
  with a shooter or arm later. Not needed for this single-button flow.
- **Voltage control instead of velocity control.** Simpler (no PID needed), but speed then sags with
  battery voltage. Velocity control is steadier and is what your tunable PID request implies.
- **Phoenix Pro (FOC).** Turn on `withEnableFOC(true)` in `IntakeIOReal` if the Kraken is licensed.
