# Team 6647 robot code architecture

The code follows 1678 Citrus Circuits' public architecture (C2025-Public → C2025-SystemCore), with
the 6647 additions listed below. Keep this structure from one season to the next, so new
programmers learn it once.

## Contents
1. Package layout
2. The IO layer (`frc.lib.io`)
3. Subsystem bases (`frc.lib.bases`)
4. Constants pattern and Ports
5. Superstructure: coordinating several subsystems
6. Commands and the ControlBoard
7. Drive (CTRE swerve) and vision
8. Autos (Choreo + AutoModeBase + AutoMirror)
9. Simulation
10. Logging and telemetry
11. What 6647 added on top of 1678, and what 6647 dropped

---

## 1. Package layout

```
src/main/java/
  frc/lib/                  reusable across seasons, NO game code
    bases/                  MotorSubsystem, ServoMotorSubsystem, FlywheelMotorSubsystem, ...
    io/                     MotorIO + TalonFX/Sim, BeamBreakIO*, VisionIO*, LightsIO*
    sim/                    RollerSim, PivotSim, LinearSim, CoupledSim, MechanismSim
    logging/                LogUtil, LoggedTracer
    util/                   Util, SynchronousPIDF, DelayedBoolean, Stopwatch, ShooterPolynomial, ...
  frc/robot/
    Robot.java, Ports.java, RobotConstants.java
    controlboard/           ControlBoard (bindings) + ControlBoardConstants (controllers, deadbands)
    subsystems/<name>/      <Name>.java + <Name>Constants.java
    subsystems/superstructure/   (recommended, see § 5)
    commands/               multi-subsystem commands only if they can't live in Superstructure
    autos/                  AutoModeBase, AutoModeSelector, AutoMirror, AutoHelpers, Main/, Secondary/
    trajectories/           PIDToPoseCommand, FollowXLine..., drive-to-pose helpers
    field/                  (recommended) season FieldConstants + AllianceUtil
src/main/deploy/choreo/     *.chor + *.traj  (deployed to the robot's deploy dir)
```

Third-party code (6328's `org.littletonrobotics.frc2026.*`) stays in its own package and keeps its
license header. Don't edit it in place unless you have to. Wrap it instead.

## 2. The IO layer (`frc.lib.io`)

`MotorIO` is the only thing a mechanism subsystem talks to:
- `updateInputs()` is called every loop by `MotorSubsystem.periodic()`. It caches position,
  velocity, stator and supply current, voltage, and the setpoint.
- `Setpoint` is an immutable description of a request. It has a `Mode` (motion magic, position,
  velocity, voltage, duty cycle, neutral, coast) and `baseUnits`. Build one with the factories:
  ```java
  public static final Setpoint DEPLOY = Setpoint.withMotionMagicSetpoint(Degrees.of(245));
  public static final Setpoint SHOOT  = Setpoint.withVelocitySetpoint(RadiansPerSecond.of(150));
  public static final Setpoint INTAKE = Setpoint.withVoltageSetpoint(Volts.of(10));
  public static final Setpoint IDLE   = Setpoint.withNeutralSetpoint();   // brake or coast per config
  public static final Setpoint FREE   = Setpoint.withCoastSetpoint();     // forced coast
  ```
- `MotorIOTalonFX` takes a `MotorIOTalonFXConfig` (`mainID`, `mainBus`, `mainName`, `mainConfig`,
  `followerIDs`, `followerBuses`, `followerNames`, `followerConfig`, `followerOpposeMain`
  (`MotorAlignmentValue[]` in Phoenix 26+), `unit`, `time`). It raises debounced **disconnect
  Alerts** for the main motor and every follower. That's a 6647 addition, so keep it.
- Control requests live in `MotorIOTalonFX` (`VoltageOut` with FOC, `MotionMagicVoltage`,
  `VelocityVoltage` on slot 1, …). **Slot convention:** slot 0 is position or motion magic, and
  slot 1 is velocity.
- `MotorIOTalonFXSim` takes a `MechanismSim` and drives the TalonFX sim state from it, so sim uses
  the same code path as the real robot.
- `BeamBreakIO` comes in DigitalIn, CANrange, CANdi and Sim flavors. It debounces and has
  `stateWait(...)` / `stateWaitIfReal(state, simSeconds)` commands.
- `VisionIOLimelight`, with 6647's additions: reject reasons, spin-rate gate, field-bounds gate,
  ambiguity gate, and std devs scaled by distance and tag count. In 2027, compare it with
  LimelightLib 2's built-in `PoseEstimateConfig` and keep whichever performs better.

## 3. Subsystem bases (`frc.lib.bases`)

| Base | Use for | Key API |
|---|---|---|
| `MotorSubsystem<IO>` | rollers, indexers, intakes | `applySetpoint`, `setpointCommand`, `followSetpointCommand(Supplier)`, `disable/enable`, `getPosition/Velocity/...` |
| `ServoMotorSubsystem<IO>` | arms, hoods, pivots, elevators (via `Util.DistanceAngleConverter`) | `nearPosition`, `waitForPositionCommand`, `setpointCommandWithWait`, `setCurrentPosition`, soft limits, optional **homing** with `ServoHomingConfig` |
| `FlywheelMotorSubsystem<IO>` | shooters | `nearVelocity`, `spunUp()`, `spunUpWide(tol)` (6647) |
| `CoupledServoMotorSubsystem` | differential or coupled mechanisms | — |
| `LimelightSubsystem<VisionIO>` | one per camera | pose stability counter (6647) |

How a subsystem works:
- `periodic()` runs `io.updateInputs()` and then `outputTelemetry()`. Override `outputTelemetry()`
  and call `super.outputTelemetry()`.
- Expose **commands**, not setters, wherever you can: `deployCommand()`,
  `setpointCommandWithWait(STOW)`. Each returns a new command on every call and requires the subsystem.
- Mechanisms with a relative encoder need **homing** (pass `ServoHomingConfig` to the
  constructor) or an absolute sensor (CANcoder) whose range of motion never crosses the
  discontinuity point.

## 4. Constants pattern and Ports

Every `<Name>Constants` has the same shape (see `templates/ServoConstants.java.txt`):
```java
public static final double kGearing = ...;                    // rotor : mechanism
public static final Angle kEpsilonThreshold = Degrees.of(2);
public static TalonFXConfiguration getFXConfig() {...}        // gains, limits, inversion, neutral
public static MotorIOTalonFXConfig getIOConfig() {...}        // ids from Ports, names, units
public static PivotSimConstants getSimConstants() {...}       // REAL MOI and hard stops (min < max)
public static MotorIOTalonFX getMotorIO() {                   // real vs sim switch lives here only
  return Robot.isReal() ? new MotorIOTalonFX(getIOConfig())
                        : new MotorIOTalonFXSim(getIOConfig(), new PivotSim(getSimConstants()));
}
```
- `Ports` is an enum of `(id, bus)`. In 2027 the bus is a `CANBus` object, not a `String` (see the
  migration doc, § 4.5). Smart IO channels go in the same enum, so all wiring is in one file.
- Comp vs. practice robot constants: 1678 used the roboRIO serial number. On Systemcore, put a
  marker file in `src/main/deploy` or use a Smart IO jumper. Don't hard-code it.

## 5. Superstructure: coordinating several subsystems

1678 has a `Superstructure extends SubsystemBase` with a `State` enum and **command factories
that compose the subsystems' own command factories**:

```java
public Command tuck() {
  return Commands.parallel(
          idleIntakes(),
          EndEffector.mInstance.setpointCommand(EndEffector.IDLE),
          Commands.sequence(
              MotionPlanner.safePivotAndElevatorToPosition(Pivot.CORAL_INTAKE, Elevator.STOW),
              Commands.parallel(
                  AlgaeDeploy.mInstance.setpointCommandWithWait(AlgaeDeploy.STOW),
                  CoralDeploy.mInstance.setpointCommandWithWait(CoralDeploy.STOW_CLEAR)
                      .onlyIf(() -> !indexerBreak.get()),
                  setState(State.TUCK))))
      .withName("Tuck");
}
```

6647's 2026 code coordinated in three ad-hoc ways instead. `Hood.periodic()` reads `Shooter.getState()`.
`IntakeCommand` and `ShootCommand` touch four subsystems and call `.schedule()` on a fifth from
`execute()`. And `DriveConstants` holds a static `supplierDirection` that commands mutate.
**For 2027, use a Superstructure:**
- Each subsystem only knows about itself, and exposes `Setpoint`s and command factories.
- `Superstructure` owns the cross-subsystem logic: "shoot when the flywheel is `spunUp()`, the hood is
  `nearPositionSetpoint()`, and the drive is aligned". It returns **named** commands that
  ControlBoard and autos both use, so autos and teleop run identical logic.
- Mechanism collision safety lives in one place (1678's `MotionPlanner`).

## 6. Commands and the ControlBoard

- `ControlBoard.configureBindings()` is called once from the `Robot()` constructor. It holds
  bindings only. Logic lives in Superstructure or subsystem factories.
- Prefer `whileTrue(cmd)` for hold-to-run and `onTrue(cmd)` for one-shot. Use
  `toggleOnTrue` sparingly, because it's confusing under pressure.
- Driver (port 0) and operator (port 1) both get rumble feedback (6647's `Rumble`/`MatchTime`
  pulse rumble at configured teleop times. Good, keep it).
- For full rules, read `command-based-rules.md`.

## 7. Drive (CTRE swerve) and vision

- `TunerConstants` is **generated by Tuner X**. Don't hand-edit it, except for constants that
  Tuner X tells you to set. Regenerate it with the 2027 Tuner X Preview for the 2027 Phoenix API.
- `GeneratedDrivetrain` extends the CTRE `SwerveDrivetrain`, with SysId routines and the
  operator-perspective logic. `Drive` is the team wrapper:
  - `setSwerveRequest`, `followSwerveRequestCommand(request, updater)`, and a default command that
    applies `DriveConstants.teleopRequestUpdater`.
  - `followChoreoTrajectory(SwerveSample)`: feedforward plus a PID on x, y and θ. Uses
    `ApplyFieldSpeeds` with wheel-force feedforwards.
  - `addVisionUpdate(pose, timestamp, stdDevs)` calls `addVisionMeasurement`.
  - The tilt check raises the odometry std devs while the robot is climbing a bump. That's a good
    6647 idea.
- **Alliance perspective:** the teleop request uses `ForwardPerspectiveValue.BlueAlliance`, so the
  joystick flip for red **must** come from a correctly updated alliance value. Use one
  `AllianceUtil`, refreshed in `disabledPeriodic()` (see `templates/AllianceUtil.java.txt`).
- Current limits: changing them mid-match with `getConfigurator().apply(config)` **blocks**
  (default timeout 0.1 s per device × 4 drive motors), which can overrun the loop. Pre-apply the
  limits, or use `apply(config, 0)` (non-blocking), or a torque-current request with a per-request limit.
- Vision: `Vision` loops over `LimelightSubsystem`s inside a per-camera try/catch (good). Publish
  the **estimator's** heading to the Limelight for MegaTag2 every loop, before you read the results.

## 8. Autos (Choreo + AutoModeBase + AutoMirror)

- `AutoModeBase(factory, name)` creates an `AutoRoutine`. `trajectory("name")` loads a `.traj`,
  swapping `Left` and `Right` if `AutoMirror` is active.
- `prepRoutine(cmd...)` binds the sequence to `routine.active()`.
- `cmdWithAccuracy(traj)` follows until the robot is within epsilon of the end pose, plus a timeout.
- Event markers: `path.atTime("intake").onTrue(...)`.
- `AutoModeSelector` maps names to constructors (`Function<AutoFactory, AutoModeBase>`), so autos
  are built lazily, and it previews the selected auto's poses on the field.
- **Mirroring:** register the left version as `AutoMirror.mirror(f, TrenchR1C::new)` instead of
  writing a `TrenchL1C` class. In the 2026 code, 12 of the 14 auto classes are 6 Left/Right pairs that differ only by `L`/`R`.
  Name the Choreo files with the full words `Left`/`Right` if you want `AutoMirror` and the
  `checkTrajectories` Gradle task to match them. The 2026 files use `L`/`R`, so that task's mirror
  check never fires.
- Alliance flipping: the `AutoFactory` is built with `useAllianceFlipping = true`, so ChoreoLib
  flips the trajectories. Your start-pose reset must use the **same** alliance source, or the
  robot resets to the wrong side.
- Read the auto delay when the auto **starts** (`Commands.defer`), not when it is constructed.

## 9. Simulation

- Every mechanism has a sim path through `getMotorIO()`. Keep it working, because it's the only
  way to test autos without the robot.
- Use **realistic** constants: the shooter's `momentOfInertia = 1e-9` makes the flywheel reach
  speed instantly, so the sim never catches spin-up-time bugs. A 4-wheel shooter is roughly
  0.002–0.01 kg·m², and you can estimate it from CAD.
- `PivotSim` passes `mechanismMinHardStop` and `mechanismMaxHardStop` to `SingleJointedArmSim`
  as min and max. **min must be < max** (`IntakeDeployConstants` has them swapped).
- maple-sim (6647): it gives game-piece physics plus `FuelSim`. It has no confirmed 2027 build, so
  gate it behind a flag, so the rest of the sim still runs without it.
- Run every auto on **both alliances** in sim. Set the alliance in the sim GUI's DS panel.

## 10. Logging and telemetry

- Start on-robot logging in the `Robot()` constructor:
  `DataLogManager.start("/U")` (Systemcore USB; on the roboRIO, `start()` uses USB automatically) +
  `DriverStation.startDataLog(DataLogManager.getLog())`. The August 2026 snapshot had no
  DataLog at all. It's back in `elevator`, so keep it as the very first thing the robot does.
- CTRE: `SignalLogger` writes `.hoot` files. Decide whether you want them (they're needed for
  SysId), and set the path to USB.
- Log every command start and end. 1678 does this with `CommandScheduler.onCommandInitialize`,
  `onCommandFinish` and `onCommandInterrupt` (it's in `templates/Robot2027.java.txt`). This
  is the fastest way to find leaked or never-scheduled commands.
- `LoggedTracer` times each part of the loop. Keep it, and watch the loop time in AdvantageScope.
- 2027: use `Telemetry.log` / `TelemetryTable` for outputs and `Tunables` for inputs (see
  `migration-2027.md` § 3.8).

## 11. 6647 additions vs. 1678, and things 6647 dropped

**Added by 6647 (worth keeping):**
- debounced disconnect Alerts in `MotorIOTalonFX`
- a vision reject-reason pipeline with std-dev scaling
- `LimelightSubsystem` pose-stability counting
- odometry std devs that grow while the robot is tilted
- `FlywheelMotorSubsystem.spunUpWide`
- `Shift` (REBUILT hub-shift timing) and `MatchTime`/`Rumble` driver cues
- `FuelSim` + maple-sim game-piece sim
- `AutoModeSelector` trajectory preview
- `checkTrajectories` Gradle task (currently disabled, and it needs `Left`/`Right` naming)
- the `AutoMirror` utility (currently unused)

**Dropped from 1678 (bring back).** `DataLogManager` was dropped too, but `elevator` already brought it back.
- command lifecycle logging (`onCommandInitialize/Finish/Interrupt`)
- the alliance refresh in `disabledPeriodic()`
- a physical brake/coast button, plus the brake setup in `disabledInit()`
- the Superstructure pattern
- CI: GitHub Actions `./gradlew build` + a formatter check on every push and PR
