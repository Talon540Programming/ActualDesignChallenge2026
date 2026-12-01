// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.intake.Intake.State;
import frc.robot.subsystems.intake.RecordingIntakeIOSim.RollerCommand;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/**
 * State-machine tests for {@link Intake}, driven entirely off {@link IntakeIOSim} physics. No
 * roboRIO, no motors, no driver station.
 *
 * <h2>How the ball gets detected here</h2>
 *
 * <p>There is no sensor to fake. {@link Intake#setSimBallLoad(boolean)} puts drag on the roller
 * {@link edu.wpi.first.wpilibj.simulation.FlywheelSim}, the measured RPM really sags, the velocity
 * PID really raises its output voltage, and the subsystem's own detection code picks that up. So
 * when a test asserts that HOLDING latched, it has transitively proved that both halves of the
 * detection condition were satisfied by real simulated physics.
 *
 * <h2>How time works here</h2>
 *
 * <p>Both the sim physics and the subsystem's detection timers advance by a fixed 0.02 s per
 * {@code periodic()} call, so they are in step by construction. {@link SimHooks#pauseTiming()} plus
 * a {@link SimHooks#stepTiming(double)} of 0.02 s per loop keeps the WPILib clock on the same 20 ms
 * tick, so anything time-based added later cannot silently drift. Always advance through
 * {@link #step()}, never call {@code intake.periodic()} directly.
 */
class IntakeTest {

  /** Matches the robot loop period and {@code IntakeIOSim.LOOP_PERIOD_SEC}. */
  private static final double LOOP_PERIOD_SEC = 0.02;

  /** Enough loops to spin the rollers up and outlast the detection startup-delay mask. */
  private static final int LOOPS_TO_CLEAR_STARTUP =
      (int) Math.ceil(IntakeConstants.BALL_DETECT_STARTUP_DELAY_SEC / LOOP_PERIOD_SEC) + 5;

  /** Generous ceilings so a regression fails with a clear message instead of hanging. */
  private static final int MAX_LOOPS_TO_DETECT = 150; // 3.0 s; expected ~10 after the load lands
  private static final int MAX_LOOPS_TO_SWING = 250; // 5.0 s; expected ~150

  private RecordingIntakeIOSim io;
  private Intake intake;

  @BeforeAll
  static void initHal() {
    assertTrue(HAL.initialize(500, 0), "HAL failed to initialize");
    // Hand the simulated clock over to the test; step() is the only thing that advances it.
    SimHooks.pauseTiming();
  }

  @AfterAll
  static void shutdownHal() {
    SimHooks.resumeTiming();
    HAL.shutdown();
  }

  @BeforeEach
  void setUp() {
    // SubsystemBase registers itself with the scheduler, so drop the previous test's Intake before
    // building a new one. Nothing here uses the scheduler to run periodic(), but a stale subsystem
    // holding a stale IntakeIOSim would still be a confusing leak between tests.
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();

    io = new RecordingIntakeIOSim();
    intake = new Intake(io);
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
  }

  // ------------------------- harness -------------------------

  /** One 20 ms robot loop: advance the simulated clock, then run the subsystem. */
  private void step() {
    SimHooks.stepTiming(LOOP_PERIOD_SEC);
    intake.periodic();
  }

  private void step(int loops) {
    for (int i = 0; i < loops; i++) {
      step();
    }
  }

  /**
   * One loop with a command running, in CommandScheduler order: subsystem periodic() first, then
   * the command's execute(). Decorators like {@code until()} only evaluate their condition inside
   * execute(), so a command under test has to be pumped and not merely initialized.
   */
  private void stepCommand(Command command, int loops) {
    for (int i = 0; i < loops; i++) {
      step();
      command.execute();
    }
  }

  /**
   * Steps until {@code done} is true.
   *
   * @return the number of loops taken.
   */
  private int stepUntil(java.util.function.BooleanSupplier done, int maxLoops, String what) {
    for (int i = 1; i <= maxLoops; i++) {
      step();
      if (done.getAsBoolean()) {
        return i;
      }
    }
    throw new AssertionError(
        what + " did not happen within " + maxLoops + " loops (" + maxLoops * LOOP_PERIOD_SEC
            + " s). Last state=" + intake.getCurrentState() + " hasBall=" + intake.hasBall()
            + " pivot=" + intake.getPivotAngleDegrees());
  }

  /**
   * Deploys, spins the rollers up, then shoves a football into them and waits for the subsystem to
   * notice. Leaves the subsystem latched in HOLDING with the load still held.
   *
   * @return loops taken from the load landing to HOLDING latching.
   */
  private int deployAndCaptureBall() {
    intake.setWantedState(State.DEPLOYED_INTAKING);
    step();
    assertEquals(
        State.DEPLOYED_INTAKING, intake.getCurrentState(), "should be intaking before the ball");

    step(LOOPS_TO_CLEAR_STARTUP);
    assertEquals(
        State.DEPLOYED_INTAKING,
        intake.getCurrentState(),
        "roller spin-up must not be mistaken for a ball");

    intake.setSimBallLoad(true);
    return stepUntil(
        () -> intake.getCurrentState() == State.HOLDING, MAX_LOOPS_TO_DETECT, "ball detection");
  }

  private double pivotError() {
    return Math.abs(io.lastPivotTargetDeg - intake.getPivotAngleDegrees());
  }

  // ------------------------- 1. starts STOWED -------------------------

  @Test
  @DisplayName("1. Boots STOWED and stays there: arm at the stow angle, rollers off, no ball")
  void startsStowed() {
    assertEquals(State.STOWED, intake.getCurrentState(), "before the first loop");

    step(25); // 0.5 s

    assertEquals(State.STOWED, intake.getCurrentState(), "after 0.5 s of idling");
    assertFalse(intake.hasBall(), "idle rollers must not look like a captured ball");
    assertEquals(RollerCommand.STOP, io.lastRollerCommand, "rollers must be off when stowed");
    assertEquals(
        IntakeConstants.PIVOT_STOWED_ANGLE_DEG,
        io.lastPivotTargetDeg,
        1e-9,
        "pivot should be commanded to the stow angle");
    assertEquals(
        IntakeConstants.PIVOT_STOWED_ANGLE_DEG,
        intake.getPivotAngleDegrees(),
        IntakeConstants.PIVOT_TOLERANCE_DEG,
        "arm should be holding the stow angle");
    assertTrue(intake.atPivotTarget(), "atPivotTarget() should agree that the arm is stowed");
  }

  // ------------------- 2. STOWED -> DEPLOYED_INTAKING -------------------

  @Test
  @DisplayName("2. Goes to DEPLOYED_INTAKING when told: arm to deploy angle, rollers pulling in")
  void deploysWhenCommanded() {
    step(5);
    assertEquals(State.STOWED, intake.getCurrentState());

    intake.setWantedState(State.DEPLOYED_INTAKING);
    step();

    assertEquals(State.DEPLOYED_INTAKING, intake.getCurrentState(), "one loop after the request");
    assertFalse(intake.hasBall(), "must not claim a ball the instant it deploys");
    assertEquals(
        RollerCommand.VELOCITY, io.lastRollerCommand, "intaking uses closed-loop roller velocity");
    assertEquals(
        IntakeConstants.ROLLER_INTAKE_RPM,
        io.lastRollerVelocityRpm,
        1e-9,
        "roller setpoint should be the intake RPM");
    assertTrue(io.lastRollerVelocityRpm > 0, "positive roller output must pull the ball IN");
    assertEquals(
        IntakeConstants.PIVOT_DEPLOYED_ANGLE_DEG,
        io.lastPivotTargetDeg,
        1e-9,
        "pivot should be commanded to the deploy angle");

    // And the arm really does swing down and the rollers really do spin up.
    step(40);
    assertTrue(
        intake.getPivotAngleDegrees() < IntakeConstants.PIVOT_STOWED_ANGLE_DEG - 30.0,
        "arm should have swung well clear of the stow angle, was "
            + intake.getPivotAngleDegrees());
    assertTrue(
        intake.getFastPlateRPM() > 500.0,
        "rollers should be spinning inward, was " + intake.getFastPlateRPM() + " RPM");
  }

  // ---------------- 3. DEPLOYED_INTAKING -> HOLDING ----------------

  @Test
  @DisplayName("3. Detects the football from roller RPM + voltage, latches HOLDING, restows the arm")
  void latchesHoldingWhenTheRollersBogDown() {
    double freeRunningRpm;

    intake.setWantedState(State.DEPLOYED_INTAKING);
    step(LOOPS_TO_CLEAR_STARTUP);
    freeRunningRpm = intake.getFastPlateRPM();
    assertTrue(
        freeRunningRpm > IntakeConstants.BALL_DETECT_RPM_THRESHOLD,
        "test setup: unloaded rollers must settle above the RPM threshold, got " + freeRunningRpm);
    assertFalse(intake.hasBall(), "unloaded rollers must not read as a ball");

    intake.setSimBallLoad(true);
    int loops =
        stepUntil(
            () -> intake.getCurrentState() == State.HOLDING, MAX_LOOPS_TO_DETECT, "ball detection");

    assertEquals(State.HOLDING, intake.getCurrentState());
    assertTrue(intake.hasBall(), "hasBall() should be true once HOLDING latches");

    // Not instant: the debounce has to elapse first. Guards against someone deleting it.
    double elapsed = loops * LOOP_PERIOD_SEC;
    assertTrue(
        elapsed > IntakeConstants.BALL_DETECT_DEBOUNCE_SEC,
        "detected too early (" + elapsed + " s); the debounce was not respected");
    assertTrue(elapsed < 1.0, "detected too late (" + elapsed + " s)");

    // The reading that triggered it. HOLDING switched the rollers to hold voltage in the same loop,
    // but these inputs were sampled before that, so they are still the loaded intaking numbers.
    // Reaching HOLDING at all also proves the voltage half of the condition was met, since the
    // detector ANDs the two -- nothing here fakes either signal.
    double loadedRpm = intake.getFastPlateRPM();
    assertTrue(
        loadedRpm < IntakeConstants.BALL_DETECT_RPM_THRESHOLD,
        "the football should have dragged the rollers under the threshold, got " + loadedRpm);
    assertTrue(
        loadedRpm < freeRunningRpm - 300.0,
        "RPM should have sagged well below free-running ("
            + freeRunningRpm
            + " -> "
            + loadedRpm
            + ")");

    // HOLDING = arm back up, rollers on the gentle squeeze voltage.
    assertEquals(
        IntakeConstants.PIVOT_STOWED_ANGLE_DEG,
        io.lastPivotTargetDeg,
        1e-9,
        "HOLDING should restow the arm");
    assertEquals(
        RollerCommand.VOLTAGE, io.lastRollerCommand, "HOLDING should use open-loop hold voltage");
    assertEquals(
        IntakeConstants.ROLLER_HOLD_VOLTS, io.lastRollerVolts, 1e-9, "hold voltage setpoint");

    // The latch is sticky: releasing the trigger is not what holds the ball.
    step(50);
    assertEquals(State.HOLDING, intake.getCurrentState(), "HOLDING should not fall out on its own");
    assertTrue(intake.hasBall());

    // And the arm actually makes it back to the stow angle.
    stepUntil(intake::atPivotTarget, MAX_LOOPS_TO_SWING, "arm returning to stow while HOLDING");
    assertEquals(
        IntakeConstants.PIVOT_STOWED_ANGLE_DEG,
        intake.getPivotAngleDegrees(),
        IntakeConstants.PIVOT_TOLERANCE_DEG,
        "arm should be back at the stow angle while holding the ball");
  }

  @Test
  @DisplayName("3b. Asking to intake again while holding a ball snaps straight back to HOLDING")
  void reIntakingWithABallStaysHolding() {
    deployAndCaptureBall();

    intake.setWantedState(State.DEPLOYED_INTAKING);
    step();

    assertEquals(
        State.HOLDING,
        intake.getCurrentState(),
        "a ball already on board should re-latch HOLDING instead of re-deploying");
  }

  @Test
  @DisplayName("3c. Intaking with nothing in the rollers never false-triggers")
  void intakingWithNoBallNeverDetects() {
    intake.setWantedState(State.DEPLOYED_INTAKING);

    // 3 s, far past both the startup-delay mask and the debounce. Roller spin-up is itself low RPM
    // at high voltage, so without the startup delay this is exactly where a false positive lands.
    step(150);

    assertEquals(
        State.DEPLOYED_INTAKING,
        intake.getCurrentState(),
        "should still be intaking; nothing was ever put in the rollers");
    assertFalse(intake.hasBall(), "spin-up and free-running must not look like a captured ball");
  }

  @Test
  @DisplayName("3d. A momentary bog-down shorter than the debounce is ignored")
  void momentaryBogDownIsIgnored() {
    intake.setWantedState(State.DEPLOYED_INTAKING);
    step(LOOPS_TO_CLEAR_STARTUP);

    // A ball glancing off the plates without being captured: load on for half the debounce window.
    // (The IO only sees the new load on the following loop, since Intake pushes it at the end of
    // periodic(), so the real loaded stretch is a loop longer than this -- still well under.)
    int blipLoops =
        Math.max(1, (int) (IntakeConstants.BALL_DETECT_DEBOUNCE_SEC / LOOP_PERIOD_SEC / 2));
    intake.setSimBallLoad(true);
    step(blipLoops);
    intake.setSimBallLoad(false);
    step();

    assertFalse(
        intake.hasBall(),
        "a " + (blipLoops * LOOP_PERIOD_SEC) + " s bog-down is shorter than the debounce");
    assertEquals(State.DEPLOYED_INTAKING, intake.getCurrentState(), "should still be intaking");
  }

  // ---------------- 4. OUTTAKING and back ----------------

  @Test
  @DisplayName("4. Goes to OUTTAKING (rollers reversed, arm down), drops the ball, and back to STOWED")
  void outtakesThenReturnsToStowed() {
    deployAndCaptureBall();
    assertTrue(intake.hasBall(), "need a ball on board to outtake");

    intake.setWantedState(State.OUTTAKING);
    step();

    assertEquals(State.OUTTAKING, intake.getCurrentState(), "one loop after the request");
    assertEquals(RollerCommand.VELOCITY, io.lastRollerCommand);
    assertEquals(
        -IntakeConstants.ROLLER_OUTTAKE_RPM,
        io.lastRollerVelocityRpm,
        1e-9,
        "outtake setpoint should be the outtake RPM, reversed");
    assertTrue(io.lastRollerVelocityRpm < 0, "outtaking must reverse the rollers");
    assertEquals(
        IntakeConstants.PIVOT_DEPLOYED_ANGLE_DEG,
        io.lastPivotTargetDeg,
        1e-9,
        "OUTTAKING should put the arm down");

    // Asking to outtake is itself the declaration that the ball is leaving: with no sensor there is
    // nothing left to watch it go, so the latch drops on the request rather than on a reading.
    assertFalse(intake.hasBall(), "OUTTAKING should clear the ball latch immediately");

    // The football clears the rollers, so the drag goes away and they come up to reverse speed.
    intake.setSimBallLoad(false);
    step(40);
    assertTrue(
        intake.getFastPlateRPM() < -200.0,
        "rollers should be running out, was " + intake.getFastPlateRPM() + " RPM");

    // Holding the button keeps it ejecting; it must not wander off on its own.
    step(10);
    assertEquals(
        State.OUTTAKING, intake.getCurrentState(), "OUTTAKING should persist while it is wanted");

    // ---- and back ----
    intake.setWantedState(State.STOWED);
    step();

    assertEquals(State.STOWED, intake.getCurrentState(), "one loop after the stow request");
    assertEquals(RollerCommand.STOP, io.lastRollerCommand, "stowing should stop the rollers");
    assertEquals(
        IntakeConstants.PIVOT_STOWED_ANGLE_DEG,
        io.lastPivotTargetDeg,
        1e-9,
        "stowing should command the stow angle");

    stepUntil(intake::atPivotTarget, MAX_LOOPS_TO_SWING, "arm returning to stow");
    assertEquals(
        IntakeConstants.PIVOT_STOWED_ANGLE_DEG,
        intake.getPivotAngleDegrees(),
        IntakeConstants.PIVOT_TOLERANCE_DEG,
        "arm should finish back at the stow angle");
    assertFalse(intake.hasBall(), "no ball left after an outtake");
  }

  // ---------------- 5. pivot Slot 0 -> Slot 1 handoff ----------------

  @Test
  @DisplayName("5. Pivot hands off Slot 0 -> Slot 1 once it is within 30 deg of the target")
  void pivotHandsOffToStiffSlotWithin30Degrees() {
    // Sitting on the stow target, error is ~0, so it is already in the stiff slot.
    step();
    assertTrue(
        io.lastUseStiffSlot, "parked on target, the pivot should already be holding in Slot 1");

    intake.setWantedState(State.DEPLOYED_INTAKING);

    boolean sawGentle = false;
    boolean sawStiffAfterGentle = false;
    double errorAtHandoff = Double.NaN;

    for (int i = 0; i < MAX_LOOPS_TO_SWING; i++) {
      step();

      // The invariant under test, checked on every single loop of the swing. getPivotAngleDegrees()
      // returns the same reading commandPivotTo() used this loop, so this is exact.
      double error = pivotError();
      boolean expectStiff = error <= IntakeConstants.PIVOT_STIFF_SLOT_THRESHOLD_DEG;
      assertEquals(
          expectStiff,
          io.lastUseStiffSlot,
          "slot choice disagreed with the "
              + IntakeConstants.PIVOT_STIFF_SLOT_THRESHOLD_DEG
              + " deg threshold at error "
              + error
              + " deg");

      if (!io.lastUseStiffSlot) {
        sawGentle = true;
      } else if (sawGentle && Double.isNaN(errorAtHandoff)) {
        sawStiffAfterGentle = true;
        errorAtHandoff = error;
      }
    }

    assertTrue(
        sawGentle, "arm starts ~98 deg from the deploy target, so it must begin in Slot 0");
    assertTrue(
        sawStiffAfterGentle,
        "arm never handed off to Slot 1 on the way to the deploy target");
    assertTrue(
        errorAtHandoff <= IntakeConstants.PIVOT_STIFF_SLOT_THRESHOLD_DEG,
        "handoff happened at " + errorAtHandoff + " deg, outside the threshold");
  }

  @Test
  @DisplayName("5b. Slot choice follows the 30 deg threshold from both sides")
  void slotChoiceFollowsThresholdFromBothSides() {
    intake.setWantedState(State.STOWED); // target = 95 deg
    step();

    // zeroPivot() teleports the arm in sim, which is a cheap way to test the threshold at a known
    // error instead of waiting for the arm to fly past it. The arm drifts a couple of degrees
    // during the loop that follows, so these offsets keep a wide margin either side of 30 deg.
    io.zeroPivot(IntakeConstants.PIVOT_STOWED_ANGLE_DEG - 45.0); // 50 deg -> error ~45
    step();
    assertTrue(
        pivotError() > IntakeConstants.PIVOT_STIFF_SLOT_THRESHOLD_DEG,
        "test setup: expected an error well outside the threshold, got " + pivotError());
    assertFalse(io.lastUseStiffSlot, "far from target must use the gentle Slot 0");

    io.zeroPivot(IntakeConstants.PIVOT_STOWED_ANGLE_DEG - 15.0); // 80 deg -> error ~15
    step();
    assertTrue(
        pivotError() < IntakeConstants.PIVOT_STIFF_SLOT_THRESHOLD_DEG,
        "test setup: expected an error well inside the threshold, got " + pivotError());
    assertTrue(io.lastUseStiffSlot, "close to target must use the stiff Slot 1");
  }

  @Test
  @DisplayName("5c. The handoff does not chatter: one slot flip per commanded move")
  void handoffDoesNotChatter() {
    step(25); // settle, stowed, in the stiff slot
    int baseline = io.slotChangeCount;

    intake.setWantedState(State.DEPLOYED_INTAKING);

    // No ball load here on purpose: nothing retargets the pivot mid-swing, so every slot flip the
    // counter sees belongs to this one commanded move. A ball latching HOLDING partway through
    // would legitimately flip the slot twice more and hide real chatter rather than catch it.
    //
    // do/while, not while: setWantedState() does not move currentState, so testing it before the
    // first step() would find STOWED and skip the whole swing.
    int loops = 0;
    do {
      step();
      loops++;
    } while (intake.getCurrentState() == State.DEPLOYED_INTAKING && loops < MAX_LOOPS_TO_SWING);

    assertTrue(
        pivotError() <= IntakeConstants.PIVOT_STIFF_SLOT_THRESHOLD_DEG,
        "test setup: arm should have closed inside the threshold, error " + pivotError() + " deg");
    assertTrue(io.lastUseStiffSlot, "the swing should have finished in the stiff slot");

    // Exactly two: stiff -> gentle when the far target arrives, gentle -> stiff at the handoff.
    // More than that means the slot is oscillating around the threshold, which on real hardware
    // would flip between PositionVoltage and PositionTorqueCurrentFOC every few loops.
    assertEquals(
        2,
        io.slotChangeCount - baseline,
        "expected one retarget flip plus one handoff across "
            + loops
            + " loops, saw "
            + (io.slotChangeCount - baseline));
  }

  // ---------------- command bindings ----------------

  @Test
  @DisplayName("deployAndIntakeCommand(): release keeps the ball if there is one, else stows")
  void deployCommandReleaseBehaviour() {
    // initialize()/end() are driven directly so the test needs no enabled driver station.
    Command deploy = intake.deployAndIntakeCommand();

    // Released with nothing on board -> stow.
    deploy.initialize();
    step();
    assertEquals(State.DEPLOYED_INTAKING, intake.getCurrentState());
    deploy.end(true);
    step();
    assertEquals(State.STOWED, intake.getCurrentState(), "no ball on release should stow");

    // Released after a capture -> keep holding it.
    deploy.initialize();
    step(LOOPS_TO_CLEAR_STARTUP);
    intake.setSimBallLoad(true);
    stepUntil(
        () -> intake.getCurrentState() == State.HOLDING, MAX_LOOPS_TO_DETECT, "ball detection");
    deploy.end(true);
    step();
    assertEquals(State.HOLDING, intake.getCurrentState(), "a ball on release should keep HOLDING");
    assertTrue(intake.hasBall());
  }

  @Test
  @DisplayName("intakeToggleCommand(): second press stows, and a capture ends it by itself")
  void intakeToggleBehaviour() {
    // Press on, press off. The toggle itself is the Trigger's job, so the test drives the command
    // the way toggleOnTrue would: schedule it, pump it, then cancel it.
    Command toggle = intake.intakeToggleCommand();
    toggle.initialize();
    stepCommand(toggle, 1);
    assertEquals(State.DEPLOYED_INTAKING, intake.getCurrentState(), "first press should deploy");
    assertFalse(toggle.isFinished(), "should keep intaking until told otherwise");

    toggle.end(true); // cancelled by the second press
    step();
    assertEquals(State.STOWED, intake.getCurrentState(), "second press should stop and stow");

    // Press on, then capture a ball: the command must finish on its own so the next press re-arms.
    toggle = intake.intakeToggleCommand();
    toggle.initialize();
    stepCommand(toggle, LOOPS_TO_CLEAR_STARTUP);
    assertFalse(toggle.isFinished(), "must not finish on spin-up alone");

    intake.setSimBallLoad(true);
    int loops = 0;
    while (!toggle.isFinished() && loops++ < MAX_LOOPS_TO_DETECT) {
      stepCommand(toggle, 1);
    }

    assertTrue(toggle.isFinished(), "detecting the ball should end the toggle command by itself");
    toggle.end(false); // the scheduler runs end() on normal completion too
    step();
    assertEquals(State.HOLDING, intake.getCurrentState(), "a capture should leave it HOLDING");
    assertTrue(intake.hasBall());
  }

  @Test
  @DisplayName("outtakeCommand() and stowCommand() drive the states they advertise")
  void outtakeAndStowCommands() {
    Command outtake = intake.outtakeCommand();
    outtake.initialize();
    step();
    assertEquals(State.OUTTAKING, intake.getCurrentState());

    outtake.end(true);
    step();
    assertEquals(State.STOWED, intake.getCurrentState(), "releasing outtake should stow");

    intake.setWantedState(State.OUTTAKING);
    step();
    assertEquals(State.OUTTAKING, intake.getCurrentState());

    Command stow = intake.stowCommand();
    stow.initialize();
    step();
    assertEquals(State.STOWED, intake.getCurrentState(), "stowCommand() should force STOWED");
  }

  @Test
  @DisplayName("zeroPivotCommand() re-declares the arm position and runs while disabled")
  void zeroPivotCommandRezeroes() {
    step(25);

    Command zero = intake.zeroPivotCommand();
    assertTrue(zero.runsWhenDisabled(), "re-zeroing must work in the pit with the robot disabled");

    io.zeroPivot(0.0); // pretend the encoder drifted to horizontal
    step();
    double before = intake.getPivotAngleDegrees();
    assertNotEquals(
        IntakeConstants.PIVOT_STOWED_ANGLE_DEG,
        before,
        1.0,
        "test setup: the arm should be away from the stow angle");

    zero.initialize();
    step();
    double after = intake.getPivotAngleDegrees();

    // Both tolerances here are loose on purpose: the one loop needed to read the new value also
    // runs a loop of Slot 0 control, and the position step produces a kD kick that pulls the arm
    // several degrees back off before we can see it. Measured ~5 deg, and the jump itself lands
    // around 80 deg, so a tighter bound on the jump fails on the kick alone rather than on any
    // regression in zeroPivot(). See the report note about pressing Y while enabled.
    assertTrue(
        after - before > 70.0,
        "re-zeroing should jump the reported angle from " + before + " up near the stow angle, "
            + "but it only reached " + after);
    assertEquals(
        IntakeConstants.PIVOT_STOWED_ANGLE_DEG,
        after,
        10.0,
        "zeroPivot should declare the arm to be on the stow hard stop");
  }

  // ---------------- plate ratio reporting ----------------

  @Test
  @DisplayName("The two guide plates report different speeds, which is what twists the football")
  void plateSpeedsDiffer() {
    intake.setWantedState(State.DEPLOYED_INTAKING);
    step(40);

    double fast = intake.getFastPlateRPM();
    double slow = intake.getSlowPlateRPM();

    assertTrue(fast > 0.0 && slow > 0.0, "both plates should be driven inward while intaking");
    assertTrue(
        fast > slow,
        "the FAST plate must out-run the slow one: fast=" + fast + " slow=" + slow);
    assertEquals(
        IntakeConstants.PLATE_SLOW_PULLEY_RATIO / IntakeConstants.PLATE_FAST_PULLEY_RATIO,
        fast / slow,
        1e-6,
        "plate speed ratio should follow the pulley ratios");
  }
}
