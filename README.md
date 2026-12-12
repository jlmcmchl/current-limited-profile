# Current-limited exponential motion profile

A time-optimal 1-D motion profile for a DC motor with a stator current limit.
At every speed the available acceleration is the lesser of:

- the **current limit**: constant, which gives the trapezoid part
- the **voltage limit** (back-EMF): affine in speed, which gives the exponential part

```
a_max(v) = min(a_I, S (1 - v / v_f))           accelerating
d_max(v) = min(d,   S_B (1 + v / v_B))         braking (plugging gets stronger with speed)
```

Each direction of travel has its own limits, so constant loads like gravity
fold in exactly (`Constraints.withConstantAccel`).

The plan is bang-(cruise)-bang, and every piece is closed form:
`Segment` has constant or affine acceleration. The only iterative step is
finding the switch point when it falls in an exponential regime. That uses
Newton's method in the regime's time variable, bracketed and safeguarded. Over
20,000 random asymmetric cases, 82% need no iterations (closed form) and the
worst needs 5. `plan()` takes about 5 µs on a desktop.

## Layout

| Path | What |
|---|---|
| `src/main/java/clprofile/` | The profile. Plain Java, no WPILib dependency. |
| `src/main/java/frc/robot/` | Sim example: two elevators, identical except the planner. |
| `src/test/java/clprofile/` | Profile tests (see below). |
| `src/test/java/frc/robot/` | Physics tests for the example. |
| `tools/analyze_log.py` | Checks a sim run from its WPILOG. |
| `tools/test_on_cm5.sh` | Runs the test suite on an arm64 coprocessor over SSH. |

## Use

```java
var limits = DirectionLimits.motor(maxVelocity, stallAccel, freeSpeed, currentAccel, currentDecel);
var profile = new CurrentLimitedProfile(Constraints.symmetric(limits).withConstantAccel(-9.8));

// every loop, from the previous setpoint (plans are time-consistent, so this is exact)
Sample next = profile.calculate(dt, setpoint, goal);
setpoint = next.state();
```

`ElevatorModel.constraints()` shows how to derive the limits from a WPILib
`DCMotor`, gearing, mass and current limit.

## Build and test

WPILib 2027 needs JDK 25. Use the one WPILib bundles:

```sh
export JAVA_HOME=~/wpilib/2027_alpha7/jdk
./gradlew test
```

## Simulation

```sh
./gradlew run                      # with the sim GUI
ELEVATOR_PRESET=realistic ./gradlew run
./gradlew run -Pheadless           # no GUI, for driving with the wpilib-simulator CLI
```

- **Autonomous** loops a script of moves: long up, long down, a mid-move reversal, and a short move.
- **Teleop**: joystick buttons 1–4 go to 0.1, 0.6, 1.1 and 1.7 m.

The sim runs two elevators with the same motor, plant and controller (model
feedforward plus a small PD). **clprofile** follows this profile.
**trapezoid** follows WPILib's `TrapezoidProfile` with the same
current-limited acceleration and cruise cap, which ignores back-EMF.

The plant is `ElevatorSim` behind an emulated motor controller. The controller
enforces the stator limit every 0.5 ms and has a fixed 12 V bus. The profile
plans with 11 V, which leaves headroom for feedback. The loop runs at 5 ms.

### Presets

- **`demo`** (default): 1× Kraken X60, 4:1, 30 mm drum, 16 kg, stator limit at
  half the stall current (172 A). This is deliberately high, so back-EMF binds over
  the top ~40% of the speed range and every phase lasts long enough to see.
- **`realistic`**: 2× Kraken X60 at 60 A each, 5:1, 20 mm drum, 8 kg. With FRC-typical
  limits, back-EMF only binds in the top ~15% of speed, so the exponential phase is a
  few tens of ms, and the gain over a trapezoid is small (0.807 s vs 0.811 s for 1.6 m).

### What to look at (AdvantageScope, `logs/*.wpilog` or live)

All signals are under `/Telemetry/Elevator/{clprofile,trapezoid}/`.

1. **Feasibility**: plot `setpoint/acceleration` together with `limits/accelMax` and
   `limits/accelMin`, which are the net acceleration bounds at the setpoint's velocity.
   - clprofile should sit *on* a bound, except while cruising, and never outside one.
   - trapezoid leaves the band whenever it's above `v*`.
2. **Which limit binds**: plot `current/stator` and `volts/applied`.
   - While `phase` reads `accel (current limit)`, the current is pinned at the limit.
   - During `accel (voltage limit)`, the applied volts sit at 11 V and the current decays.
   - The trapezoid saturates at the 12 V bus.
3. **Tracking**: `error/position`, and `move/plannedDuration` vs `move/actualDuration`.
4. **Mechanism**: `mechanism` is a `Mechanism2d` with each carriage and a grey setpoint ghost.

Note: another process on this machine already holds the NT port 5810. If it's
running when you start the sim, the robot's NT server can't bind and a live
connection goes to that process. Use the WPILOG, or stop that process first.

## Tests

`./gradlew test` runs 55 tests.

- **`SegmentTest`**: the closed forms are checked against RK4, and the series branches are checked against the closed forms at their thresholds.
- **`ConstraintsTest`**: validation, the crossover speeds, and gravity folding checked against the raw motor equation.
- **`ProfileTest`**: worked examples.
  - Matches WPILib `TrapezoidProfile` when back-EMF is negligible, and `ExponentialProfile` when the current limit never binds.
  - Matches the independent Python reference values.
  - Edge cases: start at the goal, starting backwards, overshoot, starting above the cap, goal velocity clamping, moving goals, and a regression test for replanning on the final arc into a moving goal.
- **`ProfilePropertyTest`** runs 3000 seeded random cases with asymmetric limits and any start and goal states. A failure prints its seed. It checks:
  - start and end states
  - the segments tile time continuously
  - acceleration within the limits at every velocity
  - velocity caps
  - every segment is saturated or cruising
  - replanning from any point reproduces the rest of the plan
  - mirror and translation invariance
  - bounded Newton iterations
  - duration equals an **independent minimum-time oracle** (`Oracle`), which uses numerical quadrature and its own brute-force switch search and shares no code with the planner
- **`ElevatorModelTest`**:
  - The feedforward inverts WPILib's own elevator model.
  - Every profile sample keeps current and voltage within their limits and saturates one of them.
  - Feedforward alone tracks the profile within 3 mm through the current-limited sim, while the trapezoid misses by over 20 mm.

Mutation check: 15 deliberate bugs were injected one at a time, 10 into the
profile and 5 into the example. Each one was caught by the suite.
