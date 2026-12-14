# Football Intake — Design Options & Test Guide

Team 540 · Design Challenge 2026 · stand-alone football intake

**Design revision: frame-fixed, single motor.** The intake is bolted to the frame with the rollers
permanently at the bottom position. There is no pivot, no arm, and no angle anywhere in this
subsystem. One Kraken X60 on a TalonFX drives everything.

Code lives in `src/main/java/frc/robot/subsystems/intake/`.

---

## 1. What the code does now

| Requirement | Where |
|---|---|
| File structure: `Intake` / `IntakeIO` / `IntakeIOSim` / `IntakeIOReal` / `IntakeConstants` | `subsystems/intake/` |
| `wantedState` / `currentState` state machine resolved in `periodic()` | `Intake.handleStateTransitions()` |
| Four states: IDLE, INTAKING, HOLDING, OUTTAKING | `Intake.State` |
| One Kraken X60 on TalonFX / Phoenix 6 | `IntakeIOReal` |
| Sensorless detection: RPM drop + voltage rise, startup delay, debounce | `Intake.updateBallDetection()` |
| Sim adds real roller load; detection is never faked | `IntakeIOSim.setSimBallLoad()` |
| Z toggle / X hold-outtake / V sim-ball (sim only) | `RobotContainer.configureBindings()` |
| Logging to NetworkTables **and** a `.wpilog` file, in sim and on the robot | `Robot.java` |

**11 unit tests** cover the state machine and detection, including that spin-up never
false-triggers and that a sub-debounce blip is ignored. They run the real `IntakeIOSim` physics.

### Removed in the frame-fixed revision

The pivot TalonFX and CAN ID 21, the pivot gear ratio, the stowed/deployed/min/max angles, both
position PID slots and the stiff-hold handoff, the `PositionTorqueCurrentFOC` request, the pivot
soft limits and gravity feedforward, the commented CANcoder drop-in, the `SingleJointedArmSim`, the
arm ligament in the Mechanism2d, 5 pivot logs, 8 pivot `LoggedTunableNumber`s, 7 pivot IO methods, 8
pivot input fields, the re-zero command and its keyboard C binding, and 4 pivot unit tests.

**CAN ID 21 is now free.** The pivot was the only second-motor reference in the code — there is no
follower, no third device, nothing else on the bus.

**One useful side effect: no Phoenix Pro licensed control mode is used any more.** The arm's
`PositionTorqueCurrentFOC` was the only licensed request, and its unlicensed failure mode was nasty
(the request is rejected and the arm goes limp). `VelocityVoltage` and `VoltageOut` both work
unlicensed; Pro only buys you FOC commutation, which falls back to trapezoidal gracefully.

---

## 2. Design options

### 2.1 Roller gear ratio and RPM — **applied**

Motor: Kraken X60, **5800 RPM** free speed with FOC (6000 trapezoidal), 9.37 Nm stall, 366 A stall.

Surface speed is what actually grabs a ball, so pick the wheel first, then the RPM, then the ratio.
With 2" compliant wheels (circumference 0.1596 m):

| Roller RPM | Surface speed | % of free speed @ 2:1 | Unloaded applied volts |
|---|---|---|---|
| 1200 | 3.2 m/s | 41% | ~5.0 V |
| **1800** ← current | **4.8 m/s** | **62%** | **~7.5 V** |
| 2200 | 5.9 m/s | 76% | ~9.1 V |
| 2500 *(previous)* | 6.7 m/s | 86% | ~10.3 V |

General FRC practice is an intake surface speed roughly 1.5–2× the robot's approach speed, which
puts a light game piece in the 3–6 m/s band. A foam football is light and compressible, so torque is
never the constraint — the risk at the top end is batting the ball away rather than pulling it in.

`ROLLER_GEAR_RATIO` stays at **2.0** and `ROLLER_INTAKE_RPM` is now **1800**, which is 62% of free
speed. That fraction was chosen for two separate reasons:

- **Torque headroom.** At 86% of free speed the motor is near the top of its curve with little left
  to accelerate the ball.
- **Detection headroom.** This is the important one. The voltage half of ball detection only works if
  there is room between the unloaded voltage and the 12 V rail. At 2500 RPM the loop already used
  ~10.3 V unloaded, leaving 1.7 V of signal. At 1800 RPM it uses ~7.5 V, leaving ~4.5 V.

`ROLLER_OUTTAKE_RPM` is **900** — half the intake speed, so "reverse slowly" is actually slow. It was
previously 1800, i.e. identical to the intake speed.

Alternative if you want more bite: **3:1 at 1200 RPM** (3.2 m/s, 41% of free speed) gives 50% more
torque at the wheel and even better voltage headroom, at the cost of a slower grab.

### 2.2 Control types

| Mechanism | Request | Why |
|---|---|---|
| Rollers, intaking/ejecting | `VelocityVoltage` (Slot 0) | Battery-compensated, and **ball detection depends on it** |
| Rollers, holding | `VoltageOut` | A light squeeze needs no loop |
| Rollers, idle | `NeutralOut` | Coast |

**Why voltage and not duty cycle.** The Talon closes an internal loop on applied volts, so 6 V means
6 V at a 12.6 V battery and at an 11.0 V battery. Duty cycle is a raw fraction of bus voltage, so
identical output gives less torque as the pack sags. Voltage control also keeps the gain units
stable — `ROLLER_KV = 0.248` is volts per roller rot/s; under duty cycle the same gain would be ~12×
smaller and would drift with battery state.

**Why closed-loop velocity and not open-loop voltage.** This is the choice that makes the whole
detection scheme possible, and it is a deliberate departure from 341. They drive rollers open-loop
`VoltageOut`, which means a ball makes the RPM sag while the voltage stays *fixed* — no voltage
signal exists at all, which is exactly why their detection uses torque current instead. Running a
velocity setpoint gives you a loop that fights the slowdown, and that fight is the signal.

**Alternative:** `VelocityTorqueCurrentFOC` — needs a Phoenix Pro license, and would move detection
back to current anyway (see §3.2).

Position control has no role here any more: nothing on this mechanism needs to go to or hold a
position.

### 2.3 Guide plate pulley ratio

The two plates run at different surface speeds, and the difference yaws the football into alignment.
Treat it as a differential: with contact points on opposite sides of a 4" ball (0.1016 m apart),

```
ball yaw rate  ω ≈ (v_fast − v_slow) / 0.1016
```

To turn the ball 90° in a realistic 0.3 s dwell you need ω ≈ 5.2 rad/s, so Δv ≈ 0.53 m/s. With the
slow plate at ~1.0 m/s surface speed that is a ratio of about **1.5**.

| Ratio | Δv @ 1.0 m/s slow plate | 90° turn time | Risk |
|---|---|---|---|
| 1.25 | 0.25 m/s | 0.64 s | Too slow; ball arrives unaligned |
| **1.5** (24T / 16T) | **0.5 m/s** | **0.32 s** | Good |
| 1.6 ← current | 0.6 m/s | 0.27 s | Good |
| 2.0+ | 1.0 m/s | 0.16 s | Slow plate acts as a brake — **jam risk** |

**Recommended: 1.5:1 using a 24T / 16T pulley pair.** Both are common HTD/GT2 sizes, so it is easier
to source than the current 1.6, and the difference in behavior is negligible.

**The jamming constraint is an upper bound, not a lower one.** Both plates must still be pulling the
ball *inward* — the differential should be a bias on top of two useful intake speeds, not one plate
dragging against the other. Past roughly 2:1 the slow plate is doing so little that it starts acting
as a brake, which scuffs the foam and lets the ball wedge. Staying at or under 1.6 keeps you clear of
that. Note this ratio is logged but not used for control (`getFastPlateRPM()` / `getSlowPlateRPM()`
are reporting only), so changing it is a constants edit plus a belt swap.

---

## 3. Open items

### 3.1 `ROLLER_KV` is now 0.248 — re-measure it on the real rollers

It was 0.118, which is the value for *motor* rot/s. Because `Feedback.SensorToMechanismRatio` is set
to `ROLLER_GEAR_RATIO`, every setpoint and gain is in **roller-shaft** units, so kV must be volts per
roller rot/s: 2900 RPM = 48.3 rot/s at the roller, so 12 / 48.3 ≈ **0.248**.

The old value made the feedforward ask for only half the voltage actually needed, and with
`ROLLER_KI = 0` nothing erased the rest — the rollers sat at a permanent droop well below setpoint.
That is fixed, but 0.248 is still free-speed arithmetic, not a measurement. Confirm it with a sysid
run or by recording the steady-state voltage at a known RPM, and adjust from Elastic.

### 3.2 Detection should probably use current, not voltage

You specified voltage, it is built and tested, and it works — but 341 does this instead:

```java
// Team341/FRC2026-Public, Intake.isStopped()
Math.abs(serializerInputs.velocityRPM) < 500 && Math.abs(serializerInputs.torqueCurrent) > 75
```

Same shape as ours — low speed AND high effort — but the effort term is **torque current**, not
voltage. Current is proportional to torque with no ceiling short of the current limit, whereas
applied voltage runs into the 12 V rail. The tighter your kV and the higher your setpoint, the less
voltage headroom you have, so the voltage version gets *worse* as you tune the feedforward properly.

`rollerStatorCurrentAmps` is already in the inputs and already logged, so swapping the second term is
a few lines. **Keeping voltage for now** — the 1800 RPM setpoint gives it ~4.5 V of room, which is
enough — and switch to current if it proves twitchy on the real mechanism.

### 3.3 Pressing Z while HOLDING does nothing

The state machine sees the ball latch and returns to HOLDING immediately, so the toggle command ends
on its first loop. You have to outtake (X) to clear the latch before you can intake again. That is
defensible — you already have a ball — but if a mis-detection latches HOLDING with nothing on board,
the only way out is a pointless outtake. Say the word and I will make Z clear the latch and
re-intake instead.

---

## 4. Tunable numbers and Elastic

All tunables live under NetworkTables at `/SmartDashboard/Tuning/Intake/...` and are gated by
`Constants.TUNING_MODE` (currently `true`; **set it false for competition** so a stale dashboard
value can never override a constant).

| Tunable | Units | What it does |
|---|---|---|
| `RollerIntakeRPM` | roller RPM | Intake speed. See §2.1 |
| `RollerOuttakeRPM` | roller RPM | Eject speed (sign applied by the subsystem) |
| `RollerHoldVolts` | V | Squeeze on a captured ball; 0 = coast |
| `Roller_kP/kI/kD/kS/kV` | V per roller rot/s | Velocity loop. See §3.1 |
| `BallDetectRpmThreshold` | roller RPM | Below this = bogged down |
| `BallDetectVoltsThreshold` | V | Above this = loop is fighting something |
| `BallDetectStartupDelaySec` | s | Masks spin-up |
| `BallDetectDebounceSec` | s | Rejects momentary dips |

### Setting up Elastic

1. Launch from VS Code (`Ctrl+Shift+P` → **WPILib: Start Tool** → Elastic) or run
   `C:\Users\Public\wpilib\2026\tools\Elastic.exe`.
2. **Settings → IP Address Mode.** For simulation choose **localhost**; on the real robot choose
   **Driver Station** or **Team Number** (540). This is the step people miss — left on team number,
   Elastic hunts for a roboRIO and never connects to the sim.
3. Expand the NetworkTables tree in the sidebar to `SmartDashboard → Tuning → Intake`.
4. Drag a value onto the layout. A double becomes a **Text Display**; type a new number and press
   Enter. The change reaches the motor controller on the next robot loop.
5. Save the layout so you do not rebuild it every session.

Gain edits apply immediately because `pushTunables()` watches for changes and reconfigures the Talon
slot on the spot. The setpoints and the four detection values are read straight out of `periodic()`.

For quick one-off pokes, the Sim GUI's built-in **NetworkTables** window and **OutlineViewer** also
write, and need no layout. AdvantageScope is **read-only** and cannot edit these.

---

## 5. Logging reference

Everything goes to both NetworkTables (live) and a `.wpilog` file (`logs/` in sim, the roboRIO's USB
stick on the real robot).

### Roller motor inputs — auto-logged

| Field | What a problem looks like |
|---|---|
| `rollerVelocityRPM` | Not reaching setpoint = kV too low, or the setpoint is too near free speed |
| `rollerPositionRotations` | Total roller travel; useful for correlating wear or belt skip |
| `rollerAppliedVolts` | Pinned at 12 V = saturated, the loop has nothing left to give |
| `rollerStatorCurrentAmps` | Torque actually produced. Spikes = jams or impacts. **This is the signal §3.2 would switch detection to** |
| `rollerSupplyCurrentAmps` | Battery load. Compare against your limits for brownout hunting |
| `rollerTempCelsius` | Climbing across a match = geared too aggressively or stalling too often |
| `rollerConnected` | False = CAN dropout or wrong ID. Check this first when nothing moves |

### Subsystem outputs

| Field | What it tells you |
|---|---|
| `Intake/WantedState` vs `CurrentState` | Divergence = the state machine refused a request (e.g. the ball latch) |
| `Intake/BallDetected` | The latch. Spurious trues on the real robot = friction, not thresholds |
| `Intake/BallDetect/RollerRPM` + `RpmThreshold` | Plot together: is there real margin above the line unloaded? |
| `Intake/BallDetect/RollerVolts` + `VoltsThreshold` | Same. If unloaded volts sit near the threshold, see §3.2 |
| `Intake/BallDetect/SignaturePresent` | Raw condition before debouncing — shows near-misses |
| `Intake/BallDetect/RollerRunSeconds` | Startup-delay timer; confirms the spin-up mask |
| `Intake/BallDetect/DetectSeconds` | Debounce progress; shows how close a blip came |
| `Intake/Rollers/FastPlateRPM` / `SlowPlateRPM` | The differential that turns the ball (§2.3) |

---

## 6. Phoenix Tuner X: first-time setup

One motor now, so this is much shorter than it was. Do all of it **before** running robot code.

### 6.1 Connect

1. Power the robot. Connect your laptop to the roboRIO by **USB-B** (most reliable for first setup)
   or over the radio.
2. Open Phoenix Tuner X. Under **Devices**, set the connection to `172.22.11.2` for USB, or your team
   IP `10.5.40.2` over Ethernet/radio.
3. **One Kraken** should appear. If it does not, you have a CAN wiring or termination problem — fix
   that before anything else. If *two* appear, the old pivot Talon is still on the bus; it is
   harmless but un-configured, so either remove it or leave it and know it is inert.

### 6.2 Firmware

4. Select the device → **Update Firmware** → latest 2026 Phoenix 6 release. Mismatched firmware
   causes config calls to fail in ways that look like code bugs.
5. **No Phoenix Pro license is required.** The code uses only `VelocityVoltage`, `VoltageOut` and
   `NeutralOut`, all unlicensed. Pro would add FOC commutation (a few percent of efficiency), and
   without it Phoenix falls back to trapezoidal silently.

### 6.3 Set the CAN ID

6. Select the device → **Blink** to confirm it is the roller motor you are looking at.
7. Set its ID to **20**, matching `IntakeConstants.ROLLER_CAN_ID`.
8. Give it a name ("Intake Roller"). Future you will be grateful.

### 6.4 Check direction

9. Open the device's **Control** tab. Set **Duty Cycle** and nudge the slider to **0.05** (5%).
10. **Positive output must pull a ball IN.** Watch the compliant wheels, and watch which way the two
    guide plates turn with them.
11. If it is backwards, flip `ROLLER_INVERTED` in `IntakeConstants`. Do **not** fix it by negating
    setpoints in the subsystem — the detection code uses magnitudes and the sign convention is
    assumed in several places.
12. On the **Plot** tab, watch velocity while you nudge it. Confirm velocity reads **positive** when
    the rollers pull inward.

### 6.5 Spin it by hand

13. The roller's neutral mode is already **Coast**, so with the robot disabled you can turn the
    rollers by hand. Do it: feel for belt skip, binding in the plate belts, or anything rubbing.
14. Watch the Plot tab while you spin by hand and confirm the reported velocity tracks what you are
    doing and changes sign when you reverse.
15. **Measure the gear ratio while you are here.** Turn the motor shaft exactly one revolution and
    count roller revolutions. If it is not 2.0, fix `ROLLER_GEAR_RATIO` — every RPM number, the kV
    value, and both detection thresholds depend on it.

---

## 7. Testing in simulation

Nothing here can break hardware, so this is where to shake out the logic.

1. **Start the sim.** VS Code: `Ctrl+Shift+P` → **WPILib: Simulate Robot Code** → tick **Sim GUI**.
   From a terminal you must point Gradle at WPILib's JDK, because the default `java` on this machine
   is JDK 26 and Gradle 8.11 only supports up to 23:
   ```powershell
   .\gradlew.bat simulateJava "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2026\jdk"
   ```
2. **Attach the keyboard as a controller.** In the **System Joysticks** window, drag **Keyboard 0**
   onto slot 0 of the **Joysticks** window. Without this, no button does anything.
3. **Check the key mapping.** Open **Joysticks → Keyboard 0 Settings**. You will see a row per
   button. Confirm **Button 1 = Z, 2 = X, 4 = V** (that is the default; button 3 / C is now unbound).
   To change one, click its field and press the key you want. The code binds *button numbers*, so
   remapping a key here changes which key does what without touching code.
4. **Enable.** Click **Teleoperated** in the Robot State window.
5. **Connect AdvantageScope.** Launch it (`WPILib: Start Tool` → AdvantageScope), then
   **File → Connect to Simulator**.
6. **Build the graph.** Left axis: `BallDetect/RollerRPM` + `BallDetect/RpmThreshold`. Right axis:
   `BallDetect/RollerVolts` + `BallDetect/VoltsThreshold`. Discrete strip at the bottom:
   `CurrentState`, `BallDetected`, `BallDetect/SignaturePresent`. All under
   `AdvantageKit/RealOutputs/Intake/`. Plotting each signal against its own threshold line is what
   makes the tuning legible.

### What to press, and what should happen

| Step | Action | Expected |
|---|---|---|
| 1 | Press **Z** | `CurrentState` = INTAKING, rollers spin up |
| 2 | Wait ~1 s | Settles near **1820 RPM at ~7.5 V** — RPM **above** its 1000 line, volts **below** their 9.0 line. No detection, ever |
| 3 | Hold **V** | RPM dives to **~620**, volts climb to **~10.6** — both cross their lines, `SignaturePresent` goes true |
| 4 | Keep holding | `DetectSeconds` ramps; at 0.10 s `BallDetected` latches → HOLDING, rollers drop to 0.75 V |
| 5 | Release **V** | Stays HOLDING. The latch is sticky |
| 6 | Press **Z** | Nothing — a ball is already on board. Expected; see §3.3 |
| 7 | Hold **X** | `BallDetected` clears immediately, rollers reverse to **-900 RPM** (visibly slower than intaking) |
| 8 | Release **X** | Back to IDLE, rollers stop |
| 9 | Press **Z**, then **tap V** briefly | `SignaturePresent` blips but `BallDetected` never latches — that is the debounce |
| 10 | Press **Z** twice | Second press stops and goes idle. That is the toggle |

Step 2 is the one to dwell on: it is the whole argument for the 1800 RPM setpoint. Both threshold
lines should sit visibly clear of where the signals rest, with room on both sides.

The run is saved to `logs/` as a `.wpilog`, so you can reopen it in AdvantageScope afterward or hand
the file to someone else.

### Automated tests

```powershell
.\gradlew.bat test "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2026\jdk"
```

11 tests covering the state machine and detection — including that spin-up never false-triggers
(test 3c) and that a sub-debounce blip is ignored (3d). They run the real `IntakeIOSim` physics, no
roboRIO needed.

---

## 8. Testing on the real robot

Work through §6 (Tuner X) completely first. Then:

### 8.1 Before the first enable

1. **Robot on blocks, nothing in the intake path, hands clear.** The rollers can produce real torque
   and your first enable is where a sign error shows up.
2. Open AdvantageScope and **connect to the robot** (File → Connect to Robot, or enter `10.5.40.2`).
   Build the same graph as §7 step 6.
3. Open Elastic with the tunables laid out (§4).

There is no start-position requirement any more. With the pivot gone, nothing needs to be zeroed and
nothing cares where the mechanism was when you powered on — one of the real wins of the frame-fixed
design.

### 8.2 Rollers, in stages

4. **Press Z with nothing in the intake.** Confirm the rollers spin the right way. Press Z again to
   stop if anything looks wrong.
5. **Record the unloaded baselines.** Once settled, write down `BallDetect/RollerRPM` and
   `RollerVolts`. These two numbers are the foundation of every threshold you set next.
6. **Check it reaches setpoint.** If RPM sits well below `RollerIntakeRPM` (1800), raise `Roller_kV`
   from Elastic until it does — that is §3.1 in action. If it *overshoots* and oscillates, kV is too
   high; back it off before touching kP.
7. **Feed a football in by hand**, slowly, from the front, while watching the graph. Record RPM and
   volts while it is gripped.

### 8.3 Set the thresholds from measurements

8. `BallDetectRpmThreshold` goes **between** the unloaded and loaded RPM. `BallDetectVoltsThreshold`
   goes **between** the unloaded and loaded volts. Aim for the midpoint of each gap.
9. **If either gap is small, stop and read §3.2.** A narrow voltage gap is the signal to switch the
   second term to stator current rather than to keep nudging the threshold.
10. **Tune the startup delay.** Press Z and watch `RollerRunSeconds` against when the RPM actually
    settles. The delay must outlast spin-up; 0.30 s is the starting point. Too short and every press
    of Z instantly latches HOLDING.
11. **Tune the debounce.** Too short and a ball bouncing off the plates counts as a capture; too long
    and the rollers chew on the ball before the state machine notices. 0.10 s is the starting point.

### 8.4 Full cycle

12. Intake a football off the floor at a realistic approach speed. Confirm it is detected and HOLDING
    latches without you doing anything.
13. Check `Rollers/FastPlateRPM` vs `SlowPlateRPM` and watch whether the ball actually turns (§2.3).
14. Outtake with **X**. Confirm the ball leaves gently — if 900 RPM flings it, lower
    `RollerOuttakeRPM` from Elastic.
15. **Watch for false positives.** Run the rollers empty for a full 30 s and confirm `BallDetected`
    never latches. Then deliberately rub something light against a roller and confirm it *does* — so
    you know what a friction false-positive looks like before it happens in a match.
16. **Pull the `.wpilog` off the roboRIO's USB stick** and review the session in AdvantageScope. This
    is where you will spot temperature climb, current spikes, and near-miss detections you did not
    notice live.

---

## 9. Code structure, for someone new to robot code

### The three-file IO pattern

```
Intake.java         ← decides WHAT to do (state machine, detection, logging)
    ↓ talks only through
IntakeIO.java       ← an interface: "set roller velocity", "set roller voltage", "stop"
    ↙            ↘
IntakeIOReal      IntakeIOSim    ← HOW to do it: a real Talon, or physics math
```

`RobotContainer` picks which one at startup:

```java
new Intake(RobotBase.isReal() ? new IntakeIOReal() : new IntakeIOSim());
```

**Why:** the subsystem has no idea whether it is driving a real motor. Every line of logic — the
state machine, the ball detection — is the *same code* in simulation and on the robot. A logic bug
found in sim is a real bug fixed.

**Alternative:** one class that checks `isSimulation()` inline wherever it touches hardware. Shorter
to write, but then sim and real drift apart and you cannot trust what you tested. This pattern is
AdvantageKit's house style and 341 uses it too.

### The state machine

Commands never touch the motor. They only set `wantedState`. Once per loop, `periodic()`:

1. Reads sensors (`io.updateInputs`)
2. Runs ball detection on those readings
3. Resolves `wantedState` into `currentState` (`handleStateTransitions`)
4. Applies motor output for that state (`applyState`)
5. Logs everything

**Why:** exactly one place writes to the motor, so "what is the intake doing and why" has one
answer. The alternative — commands calling `io.setRollerVelocity()` directly — means two commands
running at once can fight over the motor, and the logs cannot tell you who won.

The one subtlety is **ordering**: detection runs *before* the transition, using the previous loop's
`currentState`. That is deliberate — the readings we just took are the result of the previous loop's
outputs, so they belong together.

Now that the intake is frame-fixed, the four states differ *only* in what the rollers are doing:
off, forward fast, a gentle forward squeeze, or reverse slow. That is the whole subsystem.

### Ball detection

A football dragging on the rollers pulls them below setpoint, and the velocity PID answers with more
voltage. So a ball is **low RPM AND high voltage at the same time**. Three guards make that usable:

- **The AND.** Either signal alone is ambiguous.
- **A startup delay.** Spin-up is *also* low RPM at high voltage — identical to a ball. Without the
  mask, every press of Z would false-trigger instantly.
- **A debounce.** A ball glancing off the plates causes a brief dip that is not a capture.

The result is **latched** rather than continuously evaluated, because once HOLDING drops the rollers
to a gentle 0.75 V the stall signature disappears — but the ball has not. The latch clears only on an
explicit outtake or idle request.

**Why not a beam break:** you do not have one. **The cost:** anything that bogs the rollers reads as
a ball — a jam, debris, a roller rubbing the frame. The debounce filters noise, not a sustained
mechanical problem. **Alternative:** torque current instead of voltage, which is what 341 does and
what §3.2 recommends you move to if this proves twitchy.

### The toggle command

`intakeToggleCommand()` is `intakeCommand()` wrapped in `.until(this::hasBall)`. One button does two
jobs because the command can end two different ways:

- **Second press** cancels it → the end action runs with no ball → IDLE.
- **Ball detected** finishes it normally → the end action runs with a ball → HOLDING.

Either way the end action decides based on `hasBall()`, so there is only one place that rule lives.

**Alternative:** a boolean field toggled by `onTrue`, with the state machine reading it. That works
but splits "am I intaking" between a field and the command scheduler, and the two can disagree.

### Simulating the ball honestly

`IntakeIOSim.setSimBallLoad(true)` subtracts a voltage from what the simulated motor sees, which is
how a torque disturbance works on a DC motor. The RPM genuinely sags and the velocity PID genuinely
pushes back, so **the same detection code runs in sim as on the robot**.

**Why not just set a flag that says "ball detected":** it would prove nothing. Faking the output of
the code under test means the test passes whether or not the detection works. This way, a sim test
failing is real information.

The drag is capped at the drive voltage and always opposes it, so the football can only slow the
rollers, never drag them backwards — otherwise the gentle 0.75 V hold would get pulled into reverse,
which no amount of friction can do.

---

## 10. Open questions for you

1. **Guide plate ratio 1.6 → 1.5?** A 24T/16T pair is easier to source and behaves the same (§2.3).
2. **Should Z clear the ball latch and re-intake instead of doing nothing?** (§3.3)
3. **Is a 4" compliant wheel pair or a 2" pair going on the hex shafts?** §2.1's RPM assumes 2".
   Surface speed scales directly with wheel diameter, so 4" wheels at 1800 RPM would be 9.6 m/s —
   far too fast, and the setpoint would need halving.
4. **Is the old pivot Talon still physically on the CAN bus?** Harmless if so, but it will show up
   un-configured in Tuner X and it is worth knowing which it is.
