# Football Intake — Design Options & Test Guide

Team 540 · Design Challenge 2026 · stand-alone football intake

This document covers the design decisions that still need your input, the reference numbers
from Team 341's 2026 code, the logging/tunable reference, and the two test procedures.

Code lives in `src/main/java/frc/robot/subsystems/intake/`.

---

## 1. Spec compliance audit

### Already matched the spec

| Requirement | Where |
|---|---|
| File structure: `Intake` / `IntakeIO` / `IntakeIOSim` / `IntakeIOReal` / `IntakeConstants` | `subsystems/intake/` |
| `wantedState` / `currentState` state machine resolved in `periodic()` | `Intake.handleStateTransitions()` |
| Four states: STOWED, DEPLOYED_INTAKING, HOLDING, OUTTAKING | `Intake.State` |
| Two Kraken X60 on TalonFX / Phoenix 6 | `IntakeIOReal` |
| 341 two-slot pivot handoff at 30° error | `Intake.commandPivotTo()`, `PIVOT_STIFF_SLOT_THRESHOLD_DEG` |
| Built-in encoders only; CANcoder left as a commented drop-in | `IntakeIOReal.configurePivot()` |
| Re-zero button for the non-absolute pivot | `Intake.zeroPivotCommand()` |
| Sensorless detection: RPM drop + voltage rise, startup delay, debounce | `Intake.updateBallDetection()` |
| Sim adds real roller load, detection not faked | `IntakeIOSim.setSimBallLoad()` |

### Changed to match the spec

1. **Keyboard bindings were wrong.** Z was hold-to-intake, C was stow, V was re-zero, and the sim
   ball was on button 5 (B). Now: **Z (button 1) toggle intake, X (2) hold outtake, C (3) re-zero,
   V (4) sim ball load**. Z is now a true toggle via `toggleOnTrue` + `Intake.intakeToggleCommand()`,
   which also ends itself the moment the ball is detected so the next press re-arms it.
2. **No `.wpilog` in simulation.** `Robot.java` only wrote a log file on the real robot, so closing
   the sim lost the run. Sim now writes to `logs/` as well as NetworkTables.
3. **Tunable set was incomplete.** Only kP and kD were exposed. Now all of Slot 0 and Slot 1
   (kP/kI/kD/kG) plus the roller's kP/kI/kD/kS/kV are live-editable.

### Still open — needs your decision

Three numbers in `IntakeConstants` are wrong or questionable, detailed in §3. None of them break the
code; all three will bite on the real robot.

---

## 2. Design options

### 2.1 Roller gear ratio and RPM

Motor: Kraken X60 FOC, **5800 RPM** free speed, 9.37 Nm stall, 366 A stall.

Surface speed is what actually grabs a ball, so pick the wheel first, then the RPM, then the ratio.
With 2" compliant wheels (circumference 0.1596 m):

| Roller RPM | Surface speed | % of free speed @ 2:1 | Unloaded applied volts |
|---|---|---|---|
| 1200 | 3.2 m/s | 41% | ~5.0 V |
| **1800** | **4.8 m/s** | **62%** | **~7.5 V** |
| 2200 | 5.9 m/s | 76% | ~9.1 V |
| 2500 *(current)* | 6.7 m/s | 86% | ~10.3 V |

General FRC practice is an intake surface speed roughly 1.5–2× the robot's approach speed, which
puts a light game piece in the 3–6 m/s band. A foam football is light and compressible, so torque is
never the constraint — the risk at the top end is batting the ball away rather than pulling it in.

**Recommended: keep `ROLLER_GEAR_RATIO = 2.0`, drop `ROLLER_INTAKE_RPM` to 1800.**

Keeping 2:1 puts roller free speed at 2900 RPM, so 1800 RPM is 62% of free speed. That matters for
two separate reasons:

- **Torque headroom.** At 86% of free speed (the current 2500) the motor is near the top of its
  curve and has little left to accelerate the ball.
- **Detection headroom.** This is the important one. The voltage half of ball detection only works
  if there is room between the unloaded voltage and the 12 V rail. At 2500 RPM the loop already uses
  ~10.3 V unloaded, leaving 1.7 V of signal. At 1800 RPM it uses ~7.5 V, leaving 4.5 V — a threshold
  at 9 V then sits comfortably between unloaded and stalled.

Alternative if you want more bite: **3:1 at 1200 RPM** (3.2 m/s, 41% of free speed) gives 50% more
torque at the wheel and even better voltage headroom, at the cost of a slower grab.

### 2.2 Pivot gear ratio

Arm: ~2.5 kg, CoM at ~0.30 m, so gravity torque at horizontal is **7.36 Nm**.

| Ratio | Holding current | Arm free speed | Encoder resolution |
|---|---|---|---|
| 35:1 *(341's)* | 8.2 A | 994°/s | 10.3° per motor rotation |
| **60:1** *(current)* | **4.8 A** | **580°/s** | **6.0° per motor rotation** |
| 80:1 | 3.6 A | 435°/s | 4.5° per motor rotation |

**Recommended: keep 60:1.** Two reasons specific to this mechanism:

- **There is no absolute encoder.** Pivot position comes from the TalonFX rotor, so every bit of
  reduction is extra angular resolution and extra immunity to a miscount. 6° per motor rotation is
  comfortable.
- **Holding current.** 4.8 A to hold the arm horizontal is low enough to sit there all match without
  heating the motor. This also cross-checks `PIVOT_SLOT1_KG = 4.0` — that constant is in amps, and
  4.8 A is what the physics asks for, so the existing value is about right.

341 runs ~35:1 on a comparable arm, so that is a proven option if you want a faster deploy.

**Also worth changing: `PIVOT_STATOR_CURRENT_LIMIT_AMPS` is 60, which is very aggressive at 60:1.**
60 A produces ~92 Nm at the arm — 12× what gravity needs. Swinging 98° in 0.25 s only requires about
15 A. A limit of **30 A** keeps full performance while making a programming mistake much less likely
to bend something. Likewise `PIVOT_PEAK_TORQUE_CURRENT_AMPS = 40` could come down to ~20 A, since
that current is what the arm pushes into the hard stop with during a re-zero.

### 2.3 Control types

| Mechanism | Recommended | Why |
|---|---|---|
| Rollers | `VelocityVoltage` (Slot 0) | Battery-compensated, and **ball detection depends on it** |
| Rollers (hold) | `VoltageOut` | A light squeeze needs no loop |
| Pivot, far from target | `PositionVoltage` (Slot 0) | Repeatable kG, gentle approach |
| Pivot, near target | `PositionTorqueCurrentFOC` (Slot 1) | Stiff hold, force directly limitable |

**Why voltage and not duty cycle, anywhere.** The Talon closes an internal loop on applied volts, so
6 V means 6 V at a 12.6 V battery and at an 11.0 V battery. Duty cycle is a raw fraction of bus
voltage, so identical output gives less torque as the pack sags — on a gravity-loaded arm that means
kG stops holding partway through a match. Voltage control also keeps the gain units stable
(`PIVOT_SLOT0_KP = 24` is 24 volts per rotation of error); under duty cycle the same gains would be
~12× smaller and would drift with battery state.

**Why closed-loop velocity on the rollers specifically.** This is the choice that makes the whole
detection scheme possible, and it is a deliberate departure from 341. They drive rollers open-loop
`VoltageOut`, which means a ball makes the RPM sag while the voltage stays *fixed* — no voltage
signal exists at all, which is exactly why their detection uses torque current instead. Running a
velocity setpoint gives you a loop that fights the slowdown, and that fight is the signal.

**Alternatives considered:**

- `VelocityTorqueCurrentFOC` on the rollers — needs a Phoenix Pro license, and would move detection
  back to current anyway.
- `MotionMagicVoltage` on the pivot — **genuinely better than what we have**, and worth doing. A
  plain `PositionVoltage` step command means the full 98° error lands on the controller in one loop,
  producing a large kD kick; this is visible in the `zeroPivotCommand` test, where re-zeroing yanks
  the arm ~5° before it settles. A trapezoidal profile would ramp the setpoint instead. 341 imports
  `MotionMagicConfigs` and never uses it, so they appear to have reached the same idea and not
  finished it.
- Duty cycle anywhere — no.

### 2.4 Guide plate pulley ratio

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
| 1.6 *(current)* | 0.6 m/s | 0.27 s | Good |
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

## 3. Three findings that need a decision

### 3.1 `PIVOT_SLOT1_KP` is roughly 80× too soft

This is the most important one. Slot 1 is meant to be the *stiff* slot, and right now it is softer
than Slot 0.

Our `IntakeIOReal` sets `Feedback.SensorToMechanismRatio = PIVOT_GEAR_RATIO`, so every setpoint and
gain is in **mechanism** rotations. 341 does not do this — they convert to motor rotations by hand,
so their gains are per **motor** rotation. Comparing them requires multiplying by the gear ratio:

| | 341 | 341 in our units | Ours |
|---|---|---|---|
| Slot 1 kP | 450 A / motor-rot | **~15,700 A / mech-rot** | **180** |
| Slot 1 kD | 2.5 A / motor-rot | ~87 A / mech-rot | 6.0 |
| Slot 0 kP | 1.5 V / motor-rot | ~52 V / mech-rot | 24 |

The intuitive way to pick Slot 1 kP is "how much error saturates the torque current limit":

- At kP = 180, saturating 40 A takes **80° of error** — so it never saturates, and the stiff slot
  only ever engages inside 30°. It is effectively doing nothing.
- At kP = 14,400, saturating 40 A takes **1°**, which matches 341's behavior.
- At kP = 7,200, it takes 2°, which matches `PIVOT_TOLERANCE_DEG`.

**Recommendation: `PIVOT_SLOT1_KP = 7200`, `PIVOT_SLOT1_KD = 90`.** Start there rather than at 341's
equivalent, because a 1°-saturation hold is very abrupt and you have no absolute encoder to catch a
mis-zero. Tune it up from Elastic with the arm on blocks.

Note this is invisible in simulation — `IntakeIOSim` drives the arm with voltage only and always uses
the Slot 0 gains, so Slot 1 is untested until it runs on hardware.

### 3.2 `ROLLER_KV = 0.118` is about half what it should be

`SensorToMechanismRatio` means roller velocity and setpoints are in roller-shaft units, so kV must be
volts per *roller* rot/s. At 2:1 the roller free-speeds at 2900 RPM = 48.3 rot/s, so
**kV ≈ 12 / 48.3 = 0.248**. The current 0.118 is the value for motor rot/s — the gear ratio got
dropped.

The symptom is visible in sim today: the rollers are commanded to 2500 RPM and settle near 1700,
because the feedforward only asks for ~5 V of the ~10.4 V actually needed and `ROLLER_KI = 0` leaves
nothing to erase the rest. **Recommendation: `ROLLER_KV = 0.248`**, then re-measure. Combined with
§2.1's 1800 RPM setpoint the loop lands near setpoint with real voltage headroom left over.

### 3.3 Detection should probably use current, not voltage

You specified voltage, it is built and tested, and it works — but 341 does this instead:

```java
// Team341/FRC2026-Public, Intake.isStopped()
Math.abs(serializerInputs.velocityRPM) < 500 && Math.abs(serializerInputs.torqueCurrent) > 75
```

Same shape as ours — low speed AND high effort — but the effort term is **torque current**, not
voltage. Current is proportional to torque with no ceiling short of the current limit, whereas
applied voltage runs into the 12 V rail. The tighter your kV, the less voltage headroom you have, so
the voltage version gets *worse* as you tune the feedforward properly.

`rollerStatorCurrentAmps` is already in the inputs and already logged, so swapping the second term is
a few lines. **Recommendation: keep voltage for now** — §2.1's lower setpoint gives it ~4.5 V of room,
which is enough — and switch to current if it proves twitchy on the real mechanism.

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
| `DeployedAngleDeg` / `StowedAngleDeg` | ° | Arm end positions |
| `PivotSlot0_kP/kI/kD/kG` | V per mech rotation | Gentle approach slot |
| `PivotSlot1_kP/kI/kD/kG` | **A** per mech rotation | Stiff hold slot. See §3.1 |
| `Roller_kP/kI/kD/kS/kV` | V per roller rot/s | Velocity loop. See §3.2 |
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
slot on the spot. The four detection values are read straight out of `periodic()`.

For quick one-off pokes, the Sim GUI's built-in **NetworkTables** window and **OutlineViewer** also
write, and need no layout. AdvantageScope is **read-only** and cannot edit these.

---

## 5. Logging reference

Everything goes to both NetworkTables (live) and a `.wpilog` file (`logs/` in sim, the roboRIO's USB
stick on the real robot).

### Motor inputs — auto-logged for both motors

| Field | What a problem looks like |
|---|---|
| `roller/pivotVelocityRPM` | Not reaching setpoint = too little headroom or kV too low (§3.2) |
| `roller/pivotPositionRotations` | Pivot position drifting across a session = encoder miscount; you have no absolute reference |
| `roller/pivotAppliedVolts` | Pinned at 12 V = saturated, the loop has nothing left |
| `roller/pivotStatorCurrentAmps` | Torque actually produced. Spikes = jams, impacts, hard-stop contact |
| `roller/pivotSupplyCurrentAmps` | Battery load. Compare against your limits for brownout hunting |
| `roller/pivotTempCelsius` | Climbing across a match = geared too aggressively or holding too hard |
| `roller/pivotConnected` | False = CAN dropout or wrong ID. Check this first when nothing moves |

### Subsystem outputs

| Field | What it tells you |
|---|---|
| `Intake/WantedState` vs `CurrentState` | Divergence = the state machine refused a request (e.g. ball latch) |
| `Intake/BallDetected` | The latch. Spurious trues on the real robot = friction, not thresholds |
| `Intake/BallDetect/RollerRPM` + `RpmThreshold` | Plot together: is there real margin above the line unloaded? |
| `Intake/BallDetect/RollerVolts` + `VoltsThreshold` | Same. If unloaded volts sit near the threshold, see §3.3 |
| `Intake/BallDetect/SignaturePresent` | Raw condition before debouncing — shows near-misses |
| `Intake/BallDetect/RollerRunSeconds` | Startup-delay timer; confirms the spin-up mask |
| `Intake/BallDetect/DetectSeconds` | Debounce progress; shows how close a blip came |
| `Intake/Pivot/AngleDegrees` vs `TargetDegrees` | Tracking quality. Lag, overshoot, droop |
| `Intake/Pivot/ErrorDegrees` | Steady-state error = kG too low |
| `Intake/Pivot/UsingStiffSlot` | Should flip **once** per move. Chattering = threshold too tight |
| `Intake/Pivot/AtTarget` | Settling time |
| `Intake/Rollers/FastPlateRPM` / `SlowPlateRPM` | The differential that turns the ball (§2.4) |

---

## 6. Phoenix Tuner X: first-time setup

Do all of this **before** running robot code, with the mechanism in a state where nothing breaks if
a motor spins the wrong way.

### 6.1 Connect

1. Power the robot. Connect your laptop to the roboRIO by **USB-B** (most reliable for first setup)
   or over the radio.
2. Open Phoenix Tuner X. Under **Devices**, set the connection to `172.22.11.2` for USB, or your team
   IP `10.5.40.2` over Ethernet/radio.
3. Both Krakens should appear. If they do not, you have a CAN wiring or termination problem — fix
   that before anything else.

### 6.2 Firmware

4. Select all devices → **Update Firmware** → latest 2026 Phoenix 6 release. Mismatched firmware
   causes config calls to fail in ways that look like code bugs.
5. If you plan to use `PositionTorqueCurrentFOC` (Slot 1), check **Licensing** — it is a **Phoenix
   Pro licensed** feature, per device. Unlicensed, the request is rejected and **the arm goes limp
   exactly when it enters the stiff band**. If you are not licensed, set
   `PIVOT_SLOT1_USE_TORQUE_CURRENT = false` and re-tune Slot 1 in volts.

### 6.3 Set CAN IDs

6. Do these **one device at a time** so you never have two devices sharing an ID. Both ship as ID 0.
7. Select a device → **Blink** to confirm which physical motor you are talking to.
8. Set its ID: roller → **20**, pivot → **21** (matching `IntakeConstants`).
9. Give each a name ("Intake Roller", "Intake Pivot"). Future you will be grateful.

### 6.4 Check direction — the important part

10. With the **arm supported by hand or resting on its stop**, open the device's **Control** tab.
11. Set **Duty Cycle** and nudge the slider to **0.05** (5%). Watch which way it moves. Release.
12. The conventions the code assumes:
    - **Positive roller output must pull a ball IN.**
    - **Positive pivot output must RAISE the arm.**
13. If either is backwards, flip `ROLLER_INVERTED` / `PIVOT_INVERTED` in `IntakeConstants`. Do **not**
    fix it by negating setpoints in the subsystem — the detection code uses magnitudes and the
    gravity feedforward assumes a sign convention.
14. On the **Plot** tab, watch position while you move it. Confirm position *increases* as the arm
    rises. If it decreases, the inversion is still wrong.

### 6.5 Back-drive by hand

15. In **Config**, set the pivot's **Neutral Mode** to **Coast** temporarily.
16. Disable the robot. Move the arm through its full travel by hand. Watch for binding, belt skip, or
    the arm hitting something before the soft limits would stop it.
17. Confirm on the Plot tab that the reported angle tracks the real arm sensibly across the range, and
    note the reading at the stow hard stop — that is your `PIVOT_STOWED_ANGLE_DEG`.
18. **Set Neutral Mode back to Brake** before running code. The config in `IntakeIOReal` will set it
     anyway, but do not rely on that while you are still hand-testing.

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
   button. Confirm **Button 1 = Z, 2 = X, 3 = C, 4 = V** (that is the default). To change one, click
   its field and press the key you want. The code binds *button numbers*, so remapping a key here
   changes which key does what without touching code.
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
| 1 | Press **Z** | Arm swings 95° → -3°, rollers spin up, `CurrentState` = DEPLOYED_INTAKING |
| 2 | Wait | RPM settles **above** its threshold line, volts **below** theirs. No detection, ever |
| 3 | Hold **V** | RPM dives below its line, volts climb above theirs, `SignaturePresent` true |
| 4 | Keep holding | `DetectSeconds` ramps; at 0.10 s `BallDetected` latches → HOLDING, arm restows, rollers to hold voltage |
| 5 | Release **V** | Stays HOLDING. The latch is sticky |
| 6 | Press **Z** | Nothing — a ball is already on board. Expected; outtake to clear it |
| 7 | Hold **X** | `BallDetected` clears, arm redeploys, rollers reverse |
| 8 | Release **X** | Back to STOWED |
| 9 | Press **Z**, then **tap V** briefly | `SignaturePresent` blips but `BallDetected` never latches — that is the debounce |
| 10 | Press **Z** twice | Second press stops and stows. That is the toggle |
| 11 | Press **C** | Pivot re-zeroes; the reported angle jumps to the stow angle |

The run is saved to `logs/` as a `.wpilog`, so you can reopen it in AdvantageScope afterward or hand
the file to someone else.

### Automated tests

`.\gradlew.bat test "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2026\jdk"` runs 15 tests covering
the state machine, the two-slot handoff, and detection — including that spin-up never false-triggers
and that a sub-debounce blip is ignored. These run the real `IntakeIOSim` physics, no roboRIO needed.

---

## 8. Testing on the real robot

Work through §6 (Tuner X) completely first. Then:

### 8.1 Before the first enable

1. **Put the arm on the stow hard stop by hand.** `IntakeIOReal`'s constructor assumes the arm starts
   there and zeroes the encoder to `PIVOT_STOWED_ANGLE_DEG`. If it starts anywhere else, every angle
   is wrong by that offset and the soft limits are in the wrong place.
2. **Robot on blocks, nothing in the intake path, hands clear.** The pivot can produce a lot of torque
   (§2.2) and your first enable is where a sign error shows up.
3. Open AdvantageScope and **connect to the robot** (File → Connect to Robot, or enter `10.5.40.2`).
4. Open Elastic with the tunables laid out (§4).

### 8.2 Pivot, in stages

5. **Enable, press nothing.** The arm should hold at the stow angle. If it sags, kG is too low; if it
   grinds into the stop, your zero is off. Watch `Pivot/ErrorDegrees` and `pivotStatorCurrentAmps`.
6. **Bring the deployed angle in gradually.** Rather than commanding -3° immediately, set
   `DeployedAngleDeg` in Elastic to something safe like **60°**, press **Z**, and watch it move.
   Step it down — 40°, 20°, 0°, -3° — confirming each time that it stops where you asked and that
   nothing collides. This is the single most valuable use of the tunables.
7. **Watch the slot handoff.** `Pivot/UsingStiffSlot` should flip **once** on the way down. If it
   chatters, raise `PIVOT_STIFF_SLOT_THRESHOLD_DEG`.
8. **Tune Slot 1.** It will be far too soft out of the box (§3.1). Raise `PivotSlot1_kP` from Elastic
   until the arm holds firmly at target without buzzing. Expect to end up in the thousands.

### 8.3 Rollers

9. **Press Z with nothing in the intake.** Record `BallDetect/RollerRPM` and `RollerVolts` once
   settled. These are your unloaded baselines — write them down.
10. **Check it reaches setpoint.** If RPM sits well below `RollerIntakeRPM`, raise `Roller_kV` toward
    the §3.2 value and re-check.
11. **Feed a football in by hand**, slowly, from the front. Record RPM and volts while it is gripped.
12. **Set the thresholds from those two measurements.** `BallDetectRpmThreshold` goes between the
    unloaded and loaded RPM; `BallDetectVoltsThreshold` goes between the unloaded and loaded volts.
    Aim for the midpoint of each gap. **If either gap is small, stop and read §3.3** — that is the
    signal to switch to current.
13. **Tune the startup delay.** Press Z and watch `RollerRunSeconds` against when the RPM actually
    settles. The delay must outlast spin-up; 0.30 s is the starting point.

### 8.4 Full cycle

14. Intake a football off the floor at a realistic approach speed. Confirm it is detected, HOLDING
    latches, and the arm restows with the ball.
15. Check `Rollers/FastPlateRPM` vs `SlowPlateRPM` and watch whether the ball actually turns (§2.4).
16. Outtake with **X**. Confirm the ball leaves and the latch clears.
17. **Pull the `.wpilog` off the roboRIO's USB stick** and review the whole session in AdvantageScope.
    This is where you will spot temperature climb, current spikes, and near-miss detections you did
    not notice live.

---

## 9. Code structure, for someone new to robot code

### The three-file IO pattern

```
Intake.java         ← decides WHAT to do (state machine, detection, logging)
    ↓ talks only through
IntakeIO.java       ← an interface: "set roller velocity", "set pivot angle"
    ↙            ↘
IntakeIOReal      IntakeIOSim    ← HOW to do it: real Talons, or physics math
```

`RobotContainer` picks which one at startup:

```java
new Intake(RobotBase.isReal() ? new IntakeIOReal() : new IntakeIOSim());
```

**Why:** the subsystem has no idea whether it is driving real motors. Every line of logic —
the state machine, the ball detection, the slot handoff — is the *same code* in simulation and on the
robot. A logic bug found in sim is a real bug fixed.

**Alternative:** one class that checks `isSimulation()` inline wherever it touches hardware. Shorter
to write, but then sim and real drift apart and you cannot trust what you tested. This pattern is
AdvantageKit's house style and 341 uses it too.

### The state machine

Commands never touch motors. They only set `wantedState`. Once per loop, `periodic()`:

1. Reads sensors (`io.updateInputs`)
2. Runs ball detection on those readings
3. Resolves `wantedState` into `currentState` (`handleStateTransitions`)
4. Applies motor outputs for that state (`applyState`)
5. Logs everything

**Why:** exactly one place writes to the motors, so "what is the intake doing and why" has one
answer. The alternative — commands calling `io.setRollerVelocity()` directly — means two commands
running at once can fight over the motor, and the logs cannot tell you who won.

The one subtlety is **ordering**: detection runs *before* the transition, using the previous loop's
`currentState`. That is deliberate — the readings we just took are the result of the previous loop's
outputs, so they belong together.

### Ball detection

A football dragging on the rollers pulls them below setpoint, and the velocity PID answers with more
voltage. So a ball is **low RPM AND high voltage at the same time**. Three guards make that usable:

- **The AND.** Either signal alone is ambiguous.
- **A startup delay.** Spin-up is *also* low RPM at high voltage — identical to a ball. Without the
  mask, every deploy false-triggers instantly.
- **A debounce.** A ball glancing off the plates causes a brief dip that is not a capture.

The result is **latched** rather than continuously evaluated, because once HOLDING drops the rollers
to a gentle 0.75 V the stall signature disappears — but the ball has not. The latch clears only on an
explicit outtake or stow request.

**Why not a beam break:** you do not have one. **The cost:** anything that bogs the rollers reads as
a ball — a jam, debris, a roller rubbing the frame. The debounce filters noise, not a sustained
mechanical problem. **Alternative:** torque current instead of voltage, which is what 341 does and
what §3.3 recommends you move to if this proves twitchy.

### The two-slot pivot handoff

Far from target, the arm uses **Slot 0** (`PositionVoltage`) — gentle, so it does not slam. Inside
30°, it switches to **Slot 1** (`PositionTorqueCurrentFOC`) — stiff, so it settles hard and holds.

**Why:** one set of gains cannot do both. Stiff enough to hold position firmly means a violent kick
when a 98° error arrives; gentle enough to swing nicely means it sags at the target.

**Alternatives:** a single `MotionMagic` profile (arguably better — see §2.3, and it would remove the
kD kick); or one gentle slot plus a higher kG, which holds position less precisely.

### Simulating the ball honestly

`IntakeIOSim.setSimBallLoad(true)` subtracts a voltage from what the simulated motor sees, which is
how a torque disturbance works on a DC motor. The RPM genuinely sags and the velocity PID genuinely
pushes back, so **the same detection code runs in sim as on the robot**.

**Why not just set a flag that says "ball detected":** it would prove nothing. Faking the output of
the code under test means the test passes whether or not the detection works. This way, the sim test
failing is real information.

The drag is capped at the drive voltage so it can only slow the rollers, never reverse them —
otherwise the gentle hold voltage would get dragged backwards, which no amount of friction can do.

---

## 10. Open questions for you

1. **Do you want the recommended constants applied?** Specifically `ROLLER_INTAKE_RPM` 2500 → 1800,
   `ROLLER_KV` 0.118 → 0.248, `PIVOT_SLOT1_KP` 180 → 7200, `PIVOT_SLOT1_KD` 6 → 90,
   `PIVOT_STATOR_CURRENT_LIMIT_AMPS` 60 → 30, plate ratio 1.6 → 1.5. All are one-line edits.
2. **Is `MotionMagicVoltage` on the pivot worth adding?** It is the right answer for an arm and would
   remove the kD kick, but it is a new control mode to tune.
3. **Pressing Z while HOLDING currently does nothing.** Should it instead clear the latch and
   re-deploy, so a mis-detection can be shrugged off without an outtake?
4. **Is a 4" compliant wheel pair or a 2" pair going on the hex shafts?** §2.1's RPM assumes 2".
   Everything scales inversely with wheel diameter.
5. **Do you have a Phoenix Pro license?** Slot 1's `PositionTorqueCurrentFOC` needs one, and the
   failure mode is the arm going limp exactly when it enters the stiff band.
