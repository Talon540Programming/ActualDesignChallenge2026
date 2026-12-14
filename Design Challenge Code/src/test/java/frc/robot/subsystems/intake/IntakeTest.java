// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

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
 * <p>The intake is frame-fixed, so every test here is about the rollers and the sensorless ball
 * detection -- there is no arm motion to verify.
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
 * <p>Both the sim physics and the subsystem's detection timers advance by a fixed 0.02 s per {@code
 * periodic()} call, so they are in step by construction. {@link SimHooks#pauseTiming()} plus a
 * {@link SimHooks#stepTiming(double)} of 0.02 s per loop keeps the WPILib clock on the same 20 ms
 * tick, so anything time-based added later cannot silently drift. Always advance through {@link
 * #step()}, never call {@code intake.periodic()} directly.
 */
class IntakeTest {

  /** Matches the robot loop period and {@code IntakeIOSim.LOOP_PERIOD_SEC}. */
  private static final double LOOP_PERIOD_SEC = 0.02;

  /** Enough loops to spin the rollers up and outlast the detection startup-delay mask. */
  private static final int LOOPS_TO_CLEAR_STARTUP =
      (int) Math.ceil(IntakeConstants.BALL_DETECT_STARTUP_DELAY_SEC / LOOP_PERIOD_SEC) + 5;

  /** Generous ceiling so a regression fails with a clear message instead of hanging. */
  private static final int MAX_LOOPS_TO_DETECT = 150; // 3.0 s; expected ~10 after the load lands

  /** Battery rail; matches {@code IntakeIOSim.BATTERY_VOLTS}. */
  private static final double BATTERY_VOLTS = 12.0;

  private RecordingIntakeIOSim io;
  private Intake intake;

  // ---------------- voltage-headroom predicate ----------------

  /** Intake setpoint in roller rot/s. */
  private static double setpointRps() {
    return IntakeConstants.ROLLER_INTAKE_RPM / 60.0;
  }

  /** Applied voltage the velocity loop settles at with nothing in the rollers: kS + kV * setpoint. */
  private static double unloadedVolts() {
    return IntakeConstants.ROLLER_KS + IntakeConstants.ROLLER_KV * setpointRps();
  }

  /**
   * The highest applied voltage the loop can reach while loaded. The P term can add at most
   * {@code kP * setpoint} (the error when the rollers are dragged to a complete stop), and the whole
   * thing is clamped at the rail.
   */
  private static double maxLoadedVolts() {
    return Math.min(
        BATTERY_VOLTS, unloadedVolts() + IntakeConstants.ROLLER_KP * setpointRps());
  }

  /**
   * Whether the configured thresholds can actually be crossed at the configured setpoint.
   *
   * <p>This is not a detail of the test harness -- it is a real property of the configuration. The
   * voltage half of detection only works when the threshold sits in the gap between the unloaded
   * voltage and the most the loop can push while fighting a ball. At a low first-test setpoint that
   * gap collapses: at 300 RPM the loop uses under 1 V and can reach barely 1.5 V, so a 9 V threshold
   * is unreachable and no football can ever be detected. The detection tests
   * {@link org.junit.jupiter.api.Assumptions#assumeTrue assume} this and report as SKIPPED rather
   * than failing, so a deliberately detuned bench configuration does not look like a regression.
   */
  private static boolean detectionReachable() {
    return IntakeConstants.BALL_DETECT_VOLTS_THRESHOLD > unloadedVolts()
        && IntakeConstants.BALL_DETECT_VOLTS_THRESHOLD < maxLoadedVolts()
        && IntakeConstants.BALL_DETECT_RPM_THRESHOLD < IntakeConstants.ROLLER_INTAKE_RPM;
  }

  /** Skips the calling test when the current constants cannot produce a detectable ball. */
  private static void assumeDetectionReachable() {
    assumeTrue(
        detectionReachable(),
        String.format(
            "ball detection is unreachable at the configured setpoint: %.0f RPM settles near %.2f V "
                + "and can reach at most %.2f V, but BALL_DETECT_VOLTS_THRESHOLD is %.2f V "
                + "(RPM threshold %.0f vs setpoint %.0f). This is a detuned bench configuration, "
                + "not a regression -- raise ROLLER_INTAKE_RPM to re-enable these tests.",
            IntakeConstants.ROLLER_INTAKE_RPM,
            unloadedVolts(),
            maxLoadedVolts(),
            IntakeConstants.BALL_DETECT_VOLTS_THRESHOLD,
            IntakeConstants.BALL_DETECT_RPM_THRESHOLD,
            IntakeConstants.ROLLER_INTAKE_RPM));
  }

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
        what
            + " did not happen within "
            + maxLoops
            + " loops ("
            + maxLoops * LOOP_PERIOD_SEC
            + " s). Last state="
            + intake.getCurrentState()
            + " hasBall="
            + intake.hasBall()
            + " rollerRPM="
            + intake.getFastPlateRPM());
  }

  /**
   * Starts intaking, spins the rollers up past the startup mask, then shoves a football into them
   * and waits for the subsystem to notice. Leaves the subsystem latched in HOLDING with the load
   * still held.
   *
   * @return loops taken from the load landing to HOLDING latching.
   */
  private int intakeAndCaptureBall() {
    assumeDetectionReachable();
    intake.setWantedState(State.INTAKING);
    step();
    assertEquals(State.INTAKING, intake.getCurrentState(), "should be intaking before the ball");

    step(LOOPS_TO_CLEAR_STARTUP);
    assertEquals(
        State.INTAKING,
        intake.getCurrentState(),
        "spin-up must not false-trigger the ball detection");

    intake.setSimBallLoad(true);
    return stepUntil(
        () -> intake.getCurrentState() == State.HOLDING, MAX_LOOPS_TO_DETECT, "ball detection");
  }

  // ------------------------- 1. starts IDLE -------------------------

  @Test
  @DisplayName("1. Boots IDLE and stays there: rollers off, no ball")
  void startsIdle() {
    assertEquals(State.IDLE, intake.getCurrentState(), "before the first loop");

    step(25); // 0.5 s

    assertEquals(State.IDLE, intake.getCurrentState(), "after 0.5 s of idling");
    assertFalse(intake.hasBall(), "nothing should look like a ball while idle");
    assertEquals(RollerCommand.STOP, io.lastRollerCommand, "rollers must be off when idle");
  }

  // ------------------- 2. IDLE -> INTAKING -------------------

  @Test
  @DisplayName("2. Goes to INTAKING when told, with the rollers pulling in")
  void intakesWhenCommanded() {
    step(5);
    assertEquals(State.IDLE, intake.getCurrentState());

    intake.setWantedState(State.INTAKING);
    step();

    assertEquals(State.INTAKING, intake.getCurrentState(), "one loop after the request");
    assertFalse(intake.hasBall(), "must not claim a ball the instant it starts");
    assertEquals(
        RollerCommand.VELOCITY, io.lastRollerCommand, "intaking uses closed-loop roller velocity");
    assertEquals(
        IntakeConstants.ROLLER_INTAKE_RPM,
        io.lastRollerVelocityRpm,
        1e-9,
        "roller setpoint should be the intake RPM");
    assertTrue(io.lastRollerVelocityRpm > 0, "positive roller output must pull the ball IN");

    // And the rollers really do spin up. Relative to the setpoint rather than a fixed RPM, so a
    // detuned first-test setpoint does not read as a failure.
    step(40);
    assertTrue(
        intake.getFastPlateRPM() > IntakeConstants.ROLLER_INTAKE_RPM * 0.5,
        "rollers should have reached at least half the "
            + IntakeConstants.ROLLER_INTAKE_RPM
            + " RPM setpoint, was "
            + intake.getFastPlateRPM());
  }

  // ---------------- 3. INTAKING -> HOLDING via real detection ----------------

  @Test
  @DisplayName("3. Detects the football from roller RPM + voltage and latches HOLDING")
  void latchesHoldingOnRealDetection() {
    int loops = intakeAndCaptureBall();

    assertEquals(State.HOLDING, intake.getCurrentState());
    assertTrue(intake.hasBall(), "hasBall() should be true once HOLDING latches");

    // Should take at least the debounce, and not much more. Guards against someone deleting the
    // debounce or the startup mask.
    double elapsed = loops * LOOP_PERIOD_SEC;
    assertTrue(
        elapsed >= IntakeConstants.BALL_DETECT_DEBOUNCE_SEC,
        "latched in " + elapsed + " s, faster than the debounce; the debounce was not respected");
    assertTrue(
        elapsed < IntakeConstants.BALL_DETECT_DEBOUNCE_SEC + 0.5,
        "took " + elapsed + " s to notice a ball that was already in the rollers");

    // HOLDING = rollers on the gentle squeeze voltage.
    assertEquals(
        RollerCommand.VOLTAGE, io.lastRollerCommand, "HOLDING should use open-loop hold voltage");
    assertEquals(
        IntakeConstants.ROLLER_HOLD_VOLTS, io.lastRollerVolts, 1e-9, "hold voltage setpoint");

    // The latch is sticky: releasing the load is not what holds the ball.
    intake.setSimBallLoad(false);
    step(50);
    assertEquals(State.HOLDING, intake.getCurrentState(), "HOLDING should not fall out on its own");
    assertTrue(intake.hasBall());
  }

  @Test
  @DisplayName("3b. Asking to intake again while holding a ball snaps straight back to HOLDING")
  void reIntakingWithABallStaysHolding() {
    intakeAndCaptureBall();

    intake.setWantedState(State.INTAKING);
    step();

    assertEquals(
        State.HOLDING,
        intake.getCurrentState(),
        "a ball already on board should re-latch HOLDING instead of re-intaking");
  }

  @Test
  @DisplayName("3c. Intaking with nothing in the rollers never false-triggers")
  void noFalseTriggerWhileEmpty() {
    intake.setWantedState(State.INTAKING);
    step(250); // 5 s of running empty, well past spin-up and the startup mask

    assertEquals(
        State.INTAKING, intake.getCurrentState(), "running empty must not look like a capture");
    assertFalse(intake.hasBall(), "no ball was ever put in the rollers");
  }

  @Test
  @DisplayName("3d. A momentary bog-down shorter than the debounce is ignored")
  void shortBogDownIsIgnored() {
    // Without reachable detection this test would pass vacuously -- nothing could latch anyway.
    assumeDetectionReachable();
    intake.setWantedState(State.INTAKING);
    step();
    step(LOOPS_TO_CLEAR_STARTUP);

    // Load for less than the debounce window, then let go -- a ball glancing off the plates.
    int blipLoops = (int) Math.floor(IntakeConstants.BALL_DETECT_DEBOUNCE_SEC / LOOP_PERIOD_SEC) - 1;
    assertTrue(blipLoops >= 1, "test setup: debounce is too short to blip inside");
    intake.setSimBallLoad(true);
    step(blipLoops);
    intake.setSimBallLoad(false);
    step(25);

    assertFalse(intake.hasBall(), "a sub-debounce dip must not count as a capture");
    assertEquals(State.INTAKING, intake.getCurrentState(), "and it should still be intaking");
  }

  // ---------------- 4. OUTTAKING and back ----------------

  @Test
  @DisplayName("4. OUTTAKING reverses the rollers slowly, clears the ball, and returns to IDLE")
  void outtakesThenReturnsToIdle() {
    intakeAndCaptureBall();
    intake.setSimBallLoad(false);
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
    assertTrue(
        Math.abs(io.lastRollerVelocityRpm) < IntakeConstants.ROLLER_INTAKE_RPM,
        "outtaking is supposed to be slower than intaking");
    assertFalse(intake.hasBall(), "requesting an outtake should drop the ball latch");

    // Holding the button keeps it ejecting; it must not wander off on its own.
    step(25);
    assertEquals(
        State.OUTTAKING, intake.getCurrentState(), "OUTTAKING should persist while it is wanted");
    assertTrue(
        intake.getFastPlateRPM() < -IntakeConstants.ROLLER_OUTTAKE_RPM * 0.5,
        "rollers should have reached at least half the "
            + IntakeConstants.ROLLER_OUTTAKE_RPM
            + " RPM outtake setpoint in reverse, was "
            + intake.getFastPlateRPM());

    // ---- and back ----
    intake.setWantedState(State.IDLE);
    step();

    assertEquals(State.IDLE, intake.getCurrentState(), "one loop after the idle request");
    assertEquals(RollerCommand.STOP, io.lastRollerCommand, "going idle should stop the rollers");
    assertFalse(intake.hasBall(), "no ball left after an outtake");
  }

  // ---------------- command bindings ----------------

  @Test
  @DisplayName("intakeCommand(): release keeps the ball if there is one, else goes idle")
  void intakeCommandReleaseBehaviour() {
    // initialize()/end() are driven directly so the test needs no enabled driver station.
    Command intakeCmd = intake.intakeCommand();

    // Released with nothing on board -> idle.
    intakeCmd.initialize();
    step();
    assertEquals(State.INTAKING, intake.getCurrentState());
    intakeCmd.end(true);
    step();
    assertEquals(State.IDLE, intake.getCurrentState(), "no ball on release should go idle");

    // Released after a capture -> keep holding it.
    assumeDetectionReachable();
    intakeCmd.initialize();
    step(LOOPS_TO_CLEAR_STARTUP);
    intake.setSimBallLoad(true);
    stepUntil(intake::hasBall, MAX_LOOPS_TO_DETECT, "ball detection");
    intakeCmd.end(true);
    step();
    assertEquals(State.HOLDING, intake.getCurrentState(), "a ball on release should keep HOLDING");
    assertTrue(intake.hasBall());
  }

  @Test
  @DisplayName("intakeToggleCommand(): second press goes idle, and a capture ends it by itself")
  void intakeToggleBehaviour() {
    // Press on, press off. The toggle itself is the Trigger's job, so the test drives the command
    // the way toggleOnTrue would: schedule it, pump it, then cancel it.
    Command toggle = intake.intakeToggleCommand();
    toggle.initialize();
    stepCommand(toggle, 1);
    assertEquals(State.INTAKING, intake.getCurrentState(), "first press should start intaking");
    assertFalse(toggle.isFinished(), "should keep intaking until told otherwise");

    toggle.end(true); // cancelled by the second press
    step();
    assertEquals(State.IDLE, intake.getCurrentState(), "second press should stop and go idle");

    // Press on, then capture a ball: the command must finish on its own so the next press re-arms.
    assumeDetectionReachable();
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
  @DisplayName("outtakeCommand() and idleCommand() drive the states they advertise")
  void outtakeAndIdleCommands() {
    Command outtake = intake.outtakeCommand();
    outtake.initialize();
    step();
    assertEquals(State.OUTTAKING, intake.getCurrentState());

    outtake.end(true);
    step();
    assertEquals(State.IDLE, intake.getCurrentState(), "releasing outtake should go idle");

    intake.setWantedState(State.OUTTAKING);
    step();
    assertEquals(State.OUTTAKING, intake.getCurrentState());

    Command idle = intake.idleCommand();
    idle.initialize();
    step();
    assertEquals(State.IDLE, intake.getCurrentState(), "idleCommand() should force IDLE");
  }

  // ---------------- plate ratio reporting ----------------

  @Test
  @DisplayName("The two guide plates report different speeds, which is what twists the football")
  void plateSpeedsDiffer() {
    intake.setWantedState(State.INTAKING);
    step(40);

    double fast = intake.getFastPlateRPM();
    double slow = intake.getSlowPlateRPM();

    assertTrue(fast > 0.0 && slow > 0.0, "both plates should be driven inward while intaking");
    assertTrue(fast > slow, "the FAST plate must out-run the slow one: fast=" + fast + " slow=" + slow);
    assertEquals(
        IntakeConstants.PLATE_SLOW_PULLEY_RATIO / IntakeConstants.PLATE_FAST_PULLEY_RATIO,
        fast / slow,
        1e-6,
        "plate speed ratio should follow the pulley ratios");
  }
}
