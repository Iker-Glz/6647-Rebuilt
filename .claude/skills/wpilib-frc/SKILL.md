---
name: wpilib-frc
description: >-
  FRC robot code in Java with WPILib for Team 6647 VOLTEC, covering the 2026 roboRIO codebase and
  the 2027 Systemcore season. Use it whenever you read, write, review, debug, migrate or simulate
  robot code: subsystems, commands, triggers, autos (Choreo), swerve (CTRE Phoenix 6), vision
  (Limelight), telemetry, Tunables, build.gradle or vendordeps. Also use it for questions about
  Systemcore, WPILib 2027 API renames (edu.wpi.first to org.wpilib), command-based bugs, or getting
  a new season repo ready at kickoff. The codebase follows the 1678 Citrus Circuits frc.lib
  architecture (MotorIO, ServoMotorSubsystem, FlywheelMotorSubsystem, Ports enum, mInstance
  singletons).
---

# WPILib FRC robot code (Team 6647, 2026 roboRIO and 2027 Systemcore)

This skill covers the team's Java robot code. Follow it for all robot-code work. For anything
long, it points you to a reference file; load only the one you need.

## 0. Check versions first (every session)

WPILib 2027 is still changing. When this skill was written (2026-11-14), the latest release was
**2027.0.0-alpha-8** (released 2026-10-30). WPILib says the next release, **Beta 1, will break vendordeps**. Before
you write any import:

1. Read `build.gradle` (GradleRIO plugin id and version), `.wpilib/wpilib_preferences.json`
   (`projectYear`) and every file in `vendordeps/`.
2. Work out which world you are in, and **never mix them**:

   | Signal | World | Imports |
   |---|---|---|
   | `edu.wpi.first.GradleRIO` `2026.x`, `projectYear: "2026"` | 2026 roboRIO | `edu.wpi.first.*` |
   | 2027 GradleRIO, `projectYear` starting with `2027` | 2027 Systemcore | `org.wpilib.*` (since alpha 5) |
3. If the project is newer than alpha 8, treat `references/migration-2027.md` as a starting point
   only. Re-check renames against the installed WPILib with the steps in "How to re-verify" in that
   file. Never invent an import path. If you can't verify one, say so.

## 1. Architecture in one screen

The full guide is in `references/architecture.md`. Read it before you add a subsystem or an auto.

- `frc.lib` holds the reusable library, derived from 1678's C2025 / C2025-SystemCore. Keep it
  generic, with no game-specific code in it.
  - `io/`: `MotorIO` is abstract. It holds `Setpoint` factories: `withMotionMagicSetpoint`,
    `withPositionSetpoint`, `withVelocitySetpoint`, `withVoltageSetpoint`, `withDutyCycleSetpoint`,
    `withNeutralSetpoint` and `withCoastSetpoint`. The implementations are `MotorIOTalonFX` and
    `MotorIOTalonFXSim`, plus the `BeamBreakIO*`, `VisionIO*` and `LightsIO*` families.
  - `bases/`: `MotorSubsystem` (rollers), `ServoMotorSubsystem` (position, homing,
    `setpointCommandWithWait`), `FlywheelMotorSubsystem` (`spunUp()`),
    `CoupledServoMotorSubsystem` and `LimelightSubsystem`.
  - `sim/`: `RollerSim`, `PivotSim`, `LinearSim` and `CoupledSim`, all plugged into `MotorIOTalonFXSim`.
- `frc.robot.subsystems.<name>/` holds `<Name>.java` (a singleton `mInstance` that extends a base)
  and `<Name>Constants.java`. The constants class has `getFXConfig()`, `getIOConfig()`,
  `getSimConstants()` and `getMotorIO()`, which returns the real IO or the sim IO based on `Robot.isReal()`.
- `Ports` is an enum of every CAN ID and bus, so no IDs are hard-coded anywhere else.
- `controlboard/ControlBoard` holds all bindings. `autos/` holds `AutoModeBase` plus Choreo
  trajectories, `AutoModeSelector` and `AutoMirror`.
- `drive/` holds the CTRE Tuner X generated `TunerConstants` and `GeneratedDrivetrain`, wrapped by
  `Drive`, which handles requests, Choreo following and vision fusion.

## 2. Non-negotiable rules

These rules exist because each one was broken in the 2026 offseason code. The full list with
fixes is in `references/command-based-rules.md`, and the team history is in
`references/lessons-6647-2026.md`.

1. **Never call `.schedule()` from inside `execute()`, `periodic()` or a loop.** Compose commands
   instead (`alongWith`, `deadlineFor`, `andThen`, `Commands.parallel`), or use a Trigger. A
   command scheduled every loop runs 50 times per second and leaks. `Command.schedule()` is
   deprecated in 2027; use `CommandScheduler.getInstance().schedule(cmd)` in the rare places where
   you truly need it, such as `autonomousInit`.
2. **Declare requirements in the constructor or factory, never in `initialize()`.** The scheduler
   reads requirements when you schedule a command, before `initialize()` runs.
3. **A command that is created but not scheduled does nothing.** `new IntakeCommand(IDLE);` on its own
   line is a bug. Call the subsystem method directly, or schedule the command.
4. **Use one source of truth for the alliance.** It is refreshed in `disabledPeriodic()` and read
   everywhere through one helper. Never keep a field and a method with the same name (the
   2026 code has both `RobotConstants.isRedAlliance` and `isRedAlliance()`, and the field is
   always `false`). Don't mix in `AllianceFlipUtil.shouldFlip()` either. See
   `templates/AllianceUtil.java.txt`.
5. **Command factories must not have side effects at construction time.** For example,
   `SmartDashboard.putString(...)` at the top of `deployCommand()` runs once, when the binding is
   created. Put telemetry inside the command (`runOnce`, `beforeStarting`) or in `periodic()`.
6. **Read dashboard values when the command starts, not when it is built.** Use
   `Commands.defer(...)` or `Commands.waitTime(...)` with a supplier for things like `AutoDelay`.
7. **Test leftovers must be visible.** A hard-coded setpoint marked "para probar" must use a
   `Tunable` or a `TEST_MODE` flag, and be listed in the PR description. Never leave a commented-out
   real value behind a test value.
8. **Keep mechanism angles inside one sensor revolution.** Pick a CANcoder `MagnetOffset` and
   `AbsoluteSensorDiscontinuityPoint` so that every setpoint is in range and the arm reads
   correctly at boot. Sim hard stops must satisfy `min < max`.
9. **Before every deploy: `./gradlew build` must pass, and sim must run** (`./gradlew simulateJava`)
   for anything that touches commands, autos or setpoints.
10. **Keep `frc.lib` free of game logic.** Season-specific geometry goes in
    `frc.robot.field` or `FieldConstants`. `FieldLayout` is 2025 REEFSCAPE code that still sits in lib.

## 3. Workflows

### A. Kickoff: start the new season repo
Follow `references/checklists.md` § "Kickoff week". In short:
1. Create the project with the current 2027 WPILib VS Code (Command Robot, Java). If you import
   last year's code instead, let the importer run.
2. Copy `frc.lib` from the latest robot repo, then migrate it with `references/migration-2027.md`
   § 4 ("frc.lib migration"). The Sendable, SmartDashboard, `CANBus` and Alert changes all land there.
3. Add vendordeps from the 2027 sources in `references/migration-2027.md` § 5. Old JSON files do
   not work.
4. Add CI from `templates/github-build.yml.txt`. Add a formatter.
5. Add `Robot`, `AllianceUtil` and logging from the templates. Commit before you write any game code.

### B. Add a subsystem
1. Add the IDs to `Ports` and use a `CANBus` object (string bus constructors are removed in
   2027 Phoenix 6).
2. Copy `templates/RollerSubsystem.java.txt` or `templates/ServoSubsystem.java.txt`, together
   with its `*Constants` template.
3. Fill in the gearing, current limits, gains, sim constants (realistic MOI) and named `Setpoint`
   constants.
4. Expose **command factories** (`intakeCommand()`, `stowCommand()`) rather than public setters
   whenever you can.
5. Log state, setpoint and position in `outputTelemetry()`.
6. Register the subsystem's telemetry and run it in sim before you put it on the robot.

### C. Add an auto
1. Draw it in Choreo. Write **one** side only, and name it with `Left` or `Right` so `AutoMirror`
   can swap the names.
2. Create one `AutoModeBase` subclass. Register the other side in `AutoModeSelector` through
   `AutoMirror.mirror(f, X::new)`. Do not copy and paste a second class.
3. Use event markers (`path.atTime("intake")`) only for **robot-side** actions. Keep driving in
   the sequence.
4. Run it in sim on **both alliances** (set the alliance in the sim DS) before the robot drives it.

### D. Migrate 2026 code to 2027
Follow `references/migration-2027.md` in order. Run the scanner first:

```bash
python3 .claude/skills/wpilib-frc/scripts/check_2027_migration.py <project-root>
```

It reports every known 2026-style pattern, with the file, the line and the 2027 replacement. It
only reads files and never edits anything.

### E. Review before an event
Use `references/checklists.md` § "Pre-event code review". At minimum, check the alliance flip,
leaked commands, test values, logging to USB, CAN bus load and `build` + sim on both alliances.

## 4. Style

- Follow the team's existing code style: tabs, `mInstance` singletons, `k`-prefixed constants in
  `*Constants`, and named `Setpoint` constants (`DEPLOY`, `IDLE`). Note that WPILib's own constants
  became ALL_CAPS in 2027 (`Rotation2d.ZERO`). That does not force the team's own constants to change.
- Use units-typed values (`Angle`, `AngularVelocity`, `Voltage`) at the API boundaries. Use raw
  doubles only inside hot math.
- Comments can be in Spanish or English. Command and telemetry names should be English and stable,
  because dashboards depend on them.
- Every command gets a name (`.withName("Intake/Deploy")`). Commands v3 requires one, so start
  the habit now.

## 5. Reference index

| File | Read it when |
|---|---|
| `references/migration-2027.md` | You are porting code to 2027, fixing compile errors after an import, or need a renamed class or method. Also covers vendordeps and Systemcore hardware facts. |
| `references/architecture.md` | You are adding a subsystem, superstructure, auto or vision, or explaining how the code is organized. |
| `references/command-based-rules.md` | You are writing or reviewing any `Command`, `Trigger` or binding, or a mechanism misbehaves. |
| `references/checklists.md` | It is kickoff week, an event is coming, or you are doing a pre-match code check. |
| `references/lessons-6647-2026.md` | You are reviewing team code, or want to know what went wrong before. |
| `templates/*.txt` | You are starting a file. Copy it, rename it to `.java` and fill in the TODOs. |
| `scripts/check_2027_migration.py` | You need a migration report for a project. |
