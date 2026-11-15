# Migrating 2026 roboRIO code to 2027 Systemcore

## Contents
0. Sources and how to re-verify
1. Migration playbook (in order)
2. build.gradle and project files
3. API rename tables (packages, classes, methods, constants, HID, time, telemetry, commands)
4. frc.lib migration (Sendable, SmartDashboard, CANBus, Alert)
5. Vendor libraries
6. Systemcore hardware facts
7. Silent breaking changes (compile fine, behave differently)
8. What the 1678 C2025-SystemCore repo can and cannot teach you

---

## 0. Sources and how to re-verify

This file was written on 2026-11-14 from these sources:
- the official changelog, `wpilibsuite/wpilib-docs` `source/docs/yearly-overview/yearly-changelog.rst`
  (it covers alpha 1 through alpha 8)
- `wpilibsuite/allwpilib` main at 2026-11-13: templates, `telemetry/doc/telemetry.md` and
  `tunables/doc/tunables.md`
- `wpilibsuite/SystemcoreTesting` README and its vendor pages (2026-11-12)
- `frc1678/C2025-SystemCore` (WPILib **alpha 2**), diffed against `frc1678/C2025-Public`
  (2025 roboRIO)

Facts that came from allwpilib main may already be newer than alpha 8. Beta 1 will break
vendordeps. **When a rename below does not compile:**
1. Find the class in the installed WPILib. In VS Code, use Ctrl+Shift+P → "Java: Open Type",
   or search `~/wpilib/2027*/maven/org/wpilib/**/*sources.jar`.
2. Check the latest `yearly-changelog` at docs.wpilib.org/en/latest and the allwpilib release notes.
3. Check the matching branch of the vendor's examples, such as CTRE `Phoenix6-Examples` `2027_alphaN`.

---

## 1. Migration playbook (in order)

Don't try to fix everything at once. Each step should end with something that compiles.

1. **Install 2027 WPILib** (alpha 8 now; beta or kickoff later). It needs Java 25 and the 2027
   VS Code. Windows 10 is no longer supported.
2. **Image the Systemcore.** Alpha 7 and 8 need Systemcore image **14 or newer**. Use the web UI
   at `http://robot.local/configure` to flash it (OTA, image 12+). Set the team number in the web UI.
3. **Import the project.** Open the 2026 project in 2027 VS Code and accept the importer. It
   rewrites the `edu.wpi.first` → `org.wpilib` packages, test→utility, DriverStation→MatchState/RobotState,
   drivers, DCMotor, Color and Alert. Commit straight away ("import to 2027"), so the hand fixes
   that follow show up as a clean diff.
4. **Delete all old vendordeps and re-add the 2027 ones** (see § 5). Old JSON files do not work:
   alpha 6 and older vendordeps fail on alpha 7+.
5. **Run the scanner:**
   `python3 .claude/skills/wpilib-frc/scripts/check_2027_migration.py .`
6. **Fix `frc.lib` first** (§ 4), then `frc.robot`. Most errors come from the same few patterns
   repeated, so fix them by category with the tables in § 3.
7. **Telemetry pass.** Replace `SmartDashboard.put*`/`Sendable` with `Telemetry`, and
   `SmartDashboard.get*`/`TunableNumber` with `Tunables` (see § 3.8).
8. **Hardware pass.** Move `Ports` to `CANBus` objects (`can_s0`–`can_s4`, or a CANivore). Re-map
   DIO to Smart IO. Point logging at USB `/U`. If you keep a CANivore, install its IPK.
9. **Sim pass.** Run `./gradlew simulateJava`, try both alliances, and run every auto.
10. **Bench pass on the real robot.** Bring up one mechanism at a time with low current limits.
    Check sensor directions and that absolute encoders read correctly at boot.

---

## 2. build.gradle and project files

The importer regenerates `build.gradle`. **Re-apply your customizations by hand.** For 6647 those
are: Lombok, the maple-sim jar plus dyn4j, the `from('src') into 'backup/src'` jar copy, and the
`checkTrajectories` task.

What 1678 changed for alpha 2 (the direction still holds; exact ids and versions come from the importer):

| 2026 roboRIO | 2027 Systemcore (1678, alpha-2) |
|---|---|
| `id "edu.wpi.first.GradleRIO" version "2026.2.1"` | `id "edu.wpi.first.GradleRIO2027" version "2027.0.0-alpha-2"` (use what the importer writes) |
| `roborio(getTargetTypeClass('RoboRIO'))` | `systemcore(getTargetTypeClass('SystemCore'))` |
| `directory = '/home/lvuser/deploy'` | `directory = '/home/systemcore/deploy'` |
| `deploy.targets.roborio.artifacts.frcJava` | `deploy.targets.systemcore.artifacts.frcJava` |
| `roborioDebug/roborioRelease ... wpi.platforms.roborio` | `systemcoreDebug/systemcoreRelease ... wpi.platforms.systemcore` |
| `projectYear: "2026"` | `projectYear: "2027_alphaN"`, later `"2027"` |
| `settings.gradle` `frcYear = '2026'` | `frcYear = '2027_alphaN'`, later `'2027'` |
| `JavaVersion.VERSION_17` | **Java 25** (alpha 5+ sets source/target to 25) |
| Gradle 8.11 | **Gradle 9.4.1** (alpha 5+). Custom tasks that use deprecated Gradle APIs may break. |
| — | ZGC is the default GC (alpha 5+). Don't add your own GC flags unless you measured them. |
| 6647 builds with `includeDesktopSupport = true` | keep it, because sim needs it. 1678 set it to false. |

`Filesystem.getDeployDirectory()` keeps working, so don't hard-code `/home/...` paths.

---

## 3. API rename tables

Status column: **V** = verified in allwpilib main (2026-11-13) or the changelog. **1678** = seen in
the 1678 alpha-2 port. **C** = stated in the changelog only.

### 3.1 Packages (alpha 5+, the importer handles most of these)

| 2026 | 2027 | Status |
|---|---|---|
| `edu.wpi.first.wpilibj.TimedRobot`, `RobotBase` | `org.wpilib.framework.TimedRobot`, `RobotBase` | V |
| `edu.wpi.first.wpilibj2.command.*` | `org.wpilib.command2.*` (Commands v2) | V |
| `edu.wpi.first.wpilibj2.command.button.*` | `org.wpilib.command2.button.*` | V |
| (new) Commands v3 | `org.wpilib.command3.*` (`Mechanism`, `Scheduler`, `Trigger`) | V |
| `edu.wpi.first.wpilibj.DriverStation` | `org.wpilib.driverstation.DriverStation` (+ `MatchState`, `RobotState`) | V |
| `DriverStation.Alliance` | `org.wpilib.driverstation.Alliance` (values `RED`, `BLUE`) | V |
| `edu.wpi.first.wpilibj.Timer`, `RobotController`, `Threads`, `Notifier`, `Filesystem`, `DataLogManager` | `org.wpilib.system.*` | V |
| `edu.wpi.first.math.geometry.*` | `org.wpilib.math.geometry.*` (`Ellipse2d`, `Rectangle2d` → `shape` pkg) | V |
| `edu.wpi.first.math.kinematics.*` | `org.wpilib.math.kinematics.*` | V |
| `edu.wpi.first.math.controller.*` / `filter.*` / `trajectory.*` / `interpolation.*` | `org.wpilib.math.controller.*` and so on | V |
| `edu.wpi.first.math.MathUtil` | `org.wpilib.math.util.MathUtil` | V |
| `edu.wpi.first.math.system.plant.DCMotor` | `org.wpilib.math.system.DCMotor` | V |
| `edu.wpi.first.wpilibj.simulation.*` | `org.wpilib.simulation.*` | V |
| `edu.wpi.first.units.*`, `units.measure.*` | `org.wpilib.units.*`, `org.wpilib.units.measure.*` | V |
| `edu.wpi.first.networktables.*` | `org.wpilib.networktables.*` | V |
| `edu.wpi.first.wpilibj.Alert` | `org.wpilib.util.Alert` (new constructor, see 3.9) | V |
| `edu.wpi.first.wpilibj.DigitalInput` | `org.wpilib.hardware.discrete.DigitalInput` | V |
| `edu.wpi.first.wpilibj.AddressableLED` | `org.wpilib.hardware.led.AddressableLED` | V |
| `edu.wpi.first.wpilibj.smartdashboard.Field2d` / `Mechanism2d` | `org.wpilib.smartdashboard.Field2d` / `Mechanism2d` (log them with `Telemetry`) | V |
| `edu.wpi.first.wpilibj.Preferences` | `org.wpilib.preferences.Preferences` | V |
| `edu.wpi.first.math.Pair` | `org.wpilib.util.Pair` | V |
| `edu.wpi.first.apriltag.*`, `cscore` / `CameraServer` | moved to **vendordeps**. `AprilTagFields` is now part of `org.wpilib.fields.Fields`. | C |
| PWM motor controllers (`PWMSparkMax`, `Spark`, …) | `org.wpilib.drivers.motor.*`. `Talon` and `VictorSP` are removed. | V |

### 3.2 Classes renamed or removed

| 2026 | 2027 | Status |
|---|---|---|
| `ChassisSpeeds` (`vxMetersPerSecond`, `vyMetersPerSecond`, `omegaRadiansPerSecond`) | `ChassisVelocities` (`vx`, `vy`, `omega`). 1678 alpha-2 still had `ChassisSpeeds` but with the `vx`/`vy`/`omega` fields. | V |
| `ChassisSpeeds.fromRobotRelativeSpeeds(s, heading)` | `s.toFieldRelative(heading)` (instance method; `toRobotRelative` is the inverse) | V |
| `SwerveModuleState` (`speedMetersPerSecond`, `angle`) | `SwerveModuleVelocity` (`velocity`, `angle`) | V |
| `SmartDashboard`, `SendableChooser`, `Sendable`, `SendableBuilder` | **Removed** (alpha 7). Use `Telemetry` / `TelemetryTable` / `TelemetryLoggable`, and `Tunables` / `Tunable*` / `Selectable`. | V |
| Shuffleboard, the SmartDashboard app, PathWeaver, RobotBuilder | Removed. Use Elastic and AdvantageScope. | C |
| `XboxController`, `PS5Controller`, … | Alpha 5 replaced them with one `Gamepad` class; alpha 7 brought typed ones back. **`PS5Controller` → `DualSenseController`** and `CommandPS5Controller` → `CommandDualSenseController`. Also: `DualShock4Controller`, `SwitchProController`, `LogitechF310Controller`, `XboxController`, … | V |
| `MotorControllerGroup` | Removed | C |
| `RamseteController`, `RamseteCommand`, `SwerveControllerCommand`, `MecanumControllerCommand`, PIDCommand/PIDSubsystem-style control commands | Removed | C |
| NetworkTables 3 | Removed, NT4 only | C |
| Relay, AnalogOutput, SPI and SPI IMUs (ADIS16448/16470, ADXL345, ADXRS450), AnalogGyro, DMA, built-in accelerometer, glitch filter, interrupts, Ultrasonic, AnalogTrigger, Servo, Jaguar, Nidec | Removed (Systemcore hardware). Counters and quadrature encoders came back in alpha 7. | C |

### 3.3 Methods and fields (dropped unit suffixes, renames)

| 2026 | 2027 | Status |
|---|---|---|
| `trajectory.getStates().get(i).poseMeters` | `.pose` (alpha 2). **The trajectory API was rewritten again in alpha 7/8**, so re-check. | 1678 |
| `state.timeSeconds`, `traj.getTotalTimeSeconds()` | `state.time`, `traj.getTotalTime()` (alpha 2) | 1678 |
| `SingleJointedArmSim.getAngleRads()` / `getVelocityRadPerSec()` | `getAngle()` / `getVelocity()` | 1678 |
| `ElevatorSim.getPositionMeters()` / `getVelocityMetersPerSecond()` | `getPosition()` / `getVelocity()` | 1678 |
| `*Sim.getCurrentDrawAmps()` | `getCurrentDraw()` | 1678 |
| `DCMotorSim/FlywheelSim.getAngularVelocityRPM()` | removed. Use `getAngularVelocity()` and convert. | 1678 |
| `Commands.waitSeconds(s)` | `Commands.wait(s)` | 1678 |
| `command.schedule()` | deprecated. Use `CommandScheduler.getInstance().schedule(command)`. | V |
| `Timer.getFPGATimestamp()` | `Timer.getMonotonicTimestamp()` ("FPGA clock" → "monotonic clock"). `Timer.getTimestamp()` still exists. | V |
| `DriverStation.getAlliance()` / `getMatchTime()` / `getLocation()` / `getGameSpecificMessage()` | `MatchState.getAlliance()` / `getMatchTime()` / `getLocation()` / `getGameData()` | V |
| `DriverStation.isEnabled()` / `isAutonomous()` / `isTeleop()` / `isTest()` | `RobotState.isEnabled()` / `isAutonomous()` / `isTeleop()` / `isUtility()` | V |
| `robotInit()` | **removed**. Move its code into the `Robot()` constructor. | V |
| `testInit/testPeriodic/testExit` | `utilityInit/utilityPeriodic/utilityExit` | V |
| `MotorController.set(x)` / `stopMotor()` | `setThrottle(x)` / `disable()` (WPILib PWM controllers only; Phoenix keeps its own API) | C |
| `Pose2d.exp(twist)` | `pose.plus(twist.exp())` | C |
| `Translation2d.getAngle()` | now returns `Optional<Rotation2d>` | V |
| `MathUtil.copySignPow` | `copyDirectionPow` (there are also new 2D deadband/pow helpers for joysticks) | C |
| `RobotController.setBrownoutVoltage(...)` | 1678 commented it out at alpha 2. Brownout returned in alpha 7, so check the API. | 1678 |
| `System.getenv("serialnum")` (roboRIO serial) | Not available. 1678 hard-coded `isComp`. Use a file in `deploy/` or a jumper on Smart IO to pick comp vs. practice constants. | 1678 |

### 3.4 Constants are ALL_CAPS (alpha 7)

| 2026 | 2027 |
|---|---|
| `Rotation2d.kZero`, `kPi`, `kCW_90deg`, `kCCW_90deg` | `Rotation2d.ZERO`, `PI`, `CW_90DEG` (also `CW_PI_2`), `CCW_90DEG` (also `CCW_PI_2`). `k180deg` still exists as an alias of `PI`. |
| `Translation2d.kZero`, `Pose2d.kZero` | `Translation2d.ZERO`, `Pose2d.ZERO` |
| `Alliance.Red` / `Blue` | `Alliance.RED` / `BLUE` |
| `POVDirection.Up` (alpha 2) | `POVDirection.UP`, `UP_RIGHT`, `RIGHT`, … (`org.wpilib.driverstation.POVDirection`) |
| `Alert.AlertType.kError/kWarning/kInfo` | `Alert.Level.HIGH/MEDIUM/LOW` |
| `RumbleType.kBothRumble` and other `kX` enum values | `ALL_CAPS` (find the exact name with "Open Type") |

### 3.5 Gamepads, triggers and POV

| 2026 | 2027 | Status |
|---|---|---|
| `CommandXboxController.back()` / `start()` | `view()` / `menu()` | V |
| `.a() .b() .x() .y()` | still exist on `CommandXboxController`. The generic `CommandGamepad` uses `faceDown/faceRight/faceLeft/faceUp`. | V |
| `povUp()` and friends | still exist (`povUp`, `povUpRight`, …), plus `pov(POVDirection.UP)`. The typed Xbox class adds `dpadUp()`… | V |
| no default deadband | **all gamepads now apply a default axis deadband** (alpha 7). Don't stack a second large deadband by accident, so re-tune the drive feel. | C |
| `leftTrigger(0.1)` | still exists (`leftTrigger(threshold)`). Alpha 7 removed "Axis from Gamepad Triggers", so re-check the analog trigger reads. | V/C |
| `Trigger` | gained `ifTrue` (alpha 8). `RobotModeTriggers` still exists. | C |
| Joystick unplugged warnings | are now **Alerts** shown in the DS | C |

### 3.6 Robot class shape (alpha 7 template)

```java
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.framework.TimedRobot;

public class Robot extends TimedRobot {
  public Robot() { /* everything robotInit() used to do */ }
  @Override public void robotPeriodic() { CommandScheduler.getInstance().run(); }
  @Override public void autonomousInit() { CommandScheduler.getInstance().schedule(auto); }
  @Override public void utilityInit() { CommandScheduler.getInstance().cancelAll(); }
}
```

The alpha 7 templates have **no Main.java** ("Don't require new main class"). Construction went
back to a supplier, `Robot::new`. If the importer keeps your `Main.java`, that is fine.

### 3.7 Time

- Raw **integer** timestamps are now **nanoseconds** (alpha 7). This affects
  `RobotController.getTime()`, `getMonotonicTime()` and `WPIUtilJNI` now-style calls. DataLog and
  NT files still use microseconds. Any code that divides a raw timestamp by `1e6` is now wrong.
- `Timer.getMonotonicTimestamp()` and `Timer.getTimestamp()` return **seconds as a double**.
  Prefer these.
- Phoenix: `Utils.getCurrentTimeSeconds()` stays the timebase for `addVisionMeasurement`. Keep
  vision timestamps in the same timebase as the pose estimator.

### 3.8 Telemetry and Tunables (alpha 7): the biggest change for this team

The rule: **values you only display go to `Telemetry`; values the dashboard changes go to `Tunable`.**

```java
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.tunable.Tunables;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Selectable;

// was: SmartDashboard.putNumber("Shooter/Velocity", v);
private final TelemetryTable tel = Telemetry.getTable("Shooter");
tel.log("velocityRadPerSec", v);          // primitives, Strings, arrays
Telemetry.log("Drive/pose", pose);          // StructSerializable is detected automatically
Telemetry.log("Field", field2d);            // log complex objects EVERY loop (no putData once)

// was: SmartDashboard.putNumber + getNumber (or frc.lib.util.TunableNumber)
private final TunableDouble kP = Tunables.addDouble("Hood/kP", 10.0);
double p = kP.get();

// was: SendableChooser + SmartDashboard.putData("Auto", chooser)
Selectable<Command> autos = new Selectable<>();
autos.addDefault("Nothing", Commands.none());
autos.add("TrenchR1C", trenchR1C);
Tunables.publish("Auto", autos);            // dashboard writes /Auto/selected
Command selected = autos.getSelected();
```

- `TelemetryTable.log` takes `boolean`, `int`, `long`, `double`, `String`, arrays, `Collection`,
  struct and protobuf types, and `TelemetryLoggable` objects.
- `Telemetry.keepDuplicates(name)` and `Telemetry.setProperty(name, "unit", "\"rad/s\"")` exist.
- Tunables also have `onTune` callbacks (`TunableConfig.of(TunableOption.onTune(...))`), getter and
  setter publishing (`Tunables.getTable("drive").publishDouble("maxOutput", this::get, this::set)`)
  and `getTuneRevision()`.
- Choreo's `AutoChooser` is published with `Tunables.publish("chooser", chooser)` (ChoreoLib 2027 alpha 3).
- `SmartDashboard.setPersistent(key)` has no direct equivalent. Persist tuned values by copying
  them into the constants.
- A `Selectable` shim for 2026 dashboards exists in alpha 8 and **will be removed before kickoff**.
  Use Elastic 2027 (alpha 10+) and AdvantageScope 2027.

### 3.9 Alert (alpha 7)

```java
import org.wpilib.util.Alert;
// was: new Alert("Shooter disconnected!", Alert.AlertType.kError)
Alert a = new Alert("Motors", "SHOOTER_BACKLEFT", "Shooter disconnected!", Alert.Level.HIGH);
// also: new Alert(String id, String text, Level level)
a.set(true);
```

### 3.10 Commands v2 vs v3

- **Commands v2 still exists** in `org.wpilib.command2`. Migrating to v2-in-2027 is the low-risk
  path for this season.
- **Commands v3** (`org.wpilib.command3`) is coroutine-based (`coroutine.yield()`), uses
  `Mechanism` (an interface), requires names, and has a declarative state-machine API. Read the
  design doc (`allwpilib/design-docs/commands-v3.md`) and the `hatchbotcmdv3` example.
  Recommendation: prototype v3 in the offseason or on a test bot first. Don't switch the
  competition robot during build season unless the whole team has practiced it.
- Commands v2 changes: `Command.schedule()` is deprecated, `Subsystem.idle()` was added, and
  `Trigger.ifTrue` was added.
- Also new: the **OpMode framework** (`OpModeRobot`, FTC-style `@Autonomous` and `@Teleop`). Autos
  can be listed in the new DS through it, and ChoreoLib ships an `AutoChooserOpMode` helper. This
  is optional.

---

## 4. frc.lib migration (the 1678-derived library)

1678's SystemCore repo is on **alpha 2**, so it does NOT cover these. You have to do them yourself:

1. **Sendable is gone.** `MotorIO.initSendable(SendableBuilder)`, `MotorSubsystem.initSendable`,
   `ServoMotorSubsystem.initSendable`, `Drive.initSendable`, `PhysicalButton`, `IntakeDeploy` and
   others all override it.
   - Replace each one with an `outputTelemetry()` that calls `TelemetryTable.log(...)` every loop.
     `MotorSubsystem.periodic()` already calls `outputTelemetry()`.
   - Give `MotorIO` a `logTo(TelemetryTable t)` method that logs position, velocity, currents,
     voltage, setpoint, mode, and the `connected` flag.
   - Remove the `SmartDashboard.putData(subsystem)` calls in `Robot`.
2. **Coast toggle.** `MotorSubsystem` reads `SmartDashboard.getBoolean("Coast/" + name)`. Replace
   it with a `TunableBoolean`, or better, a physical brake/coast button on Smart IO, the way 1678
   does with `PhysicalButton`.
3. **`TunableNumber` → `Tunables.addDouble`.** Delete `frc.lib.util.TunableNumber` and the mock
   `LoggedTunableNumber`.
4. **Mock `Logger` (org.littletonrobotics…Mock.Logger)** → `Telemetry.log`. Or adopt
   **AdvantageKit v27** (there are Systemcore alphas, and it gives deterministic replay). Decide
   this at kickoff, not mid-season.
5. **CAN bus strings → `CANBus` objects.** Phoenix 6 removed the device constructors that take a
   `String` bus (25.90.0-alpha-2 and later). `MotorIOTalonFXConfig.mainBus` / `followerBuses`,
   `new CANcoder(id, bus)` and `Ports.bus` must carry a `CANBus`:
   ```java
   import com.ctre.phoenix6.CANBus;
   import org.wpilib.hardware.bus.CANPort;
   public static final CANBus MECH_BUS = new CANBus(CANPort.CAN_S0);   // Systemcore native bus S0
   public static final CANBus DRIVE_BUS = new CANBus("canivore");      // only if you keep a CANivore
   ```
   Systemcore has **5 native CAN buses** (`CAN_S0`–`CAN_S4`, NT names `can_s0`–`can_s4`). Split the
   devices across them, for example drive on S0, shooter on S1, intake on S2. In the 2026 code the
   mechanisms are on the `6647_Mechanisms` CANivore and the swerve is on the roboRIO bus
   (`new CANBus("")`). Map both explicitly, because `""` has no meaning on Systemcore.
6. **Alert constructor** (§ 3.9) in `MotorIOTalonFX` disconnect alerts.
7. **Sim classes:** apply the § 3.3 renames in `PivotSim`, `LinearSim` and `RollerSim`. 1678's
   alpha-2 versions are the reference, and your `frc.lib/sim` files differ from them by exactly these lines.
8. **`Util.epsilonEquals(ChassisSpeeds…)`** → `ChassisVelocities` with `vx`/`vy`/`omega`.
9. **`LogUtil.recordTrajectory`** depends on `Trajectory.State`. The alpha 7/8 trajectory rewrite
   ("TrajectorySample only contains time", "Remove Trajectory's dependence on Pose2d") will break
   it. Rewrite it against the new API, or log Choreo samples directly.
10. **`FieldLayout`** is REEFSCAPE (2025) code. Delete it from lib. Keep only `handleAllianceFlip`,
    in an `AllianceUtil`, and use the 2027 game's `FieldConstants` / `Fields`.
11. **Beam breaks:** `BeamBreakIODigitalIn` channels must be re-mapped to Smart IO, and the
    polarity re-checked (beta and production units are pull-up). `BeamBreakIOCANRange` and the
    `CANdi` constructor need `CANBus` objects (item 5).

---

## 5. Vendor libraries (as of 2026-11-12, for WPILib alpha 7 and 8)

| Library | 2027 version | Notes |
|---|---|---|
| CTRE Phoenix 6 | **26.70.0-alpha-2** (firmware 26.70.x) | Pick it from the vendor JSON list in VS Code. String-bus constructors are gone. Devices are no longer Sendable. Needs Tuner X **Preview**. Phoenix 5 is not available. CANivore needs the `canivore-usb` IPK installed through the Systemcore web UI. |
| ChoreoLib | **2027.0.0-alpha-3** `https://choreo.autos/lib/ChoreoLib2027Alpha.json` | Same API as 2026.0.3. Needs **Choreo GUI 2027.0.0-alpha-3**. Samples still have `getChassisSpeeds()`. Publish the chooser with `Tunables.publish`. |
| Limelight | **LimelightLib alpha7** `https://limelightvision.github.io/limelightlib-public/LimelightLib-alpha7.json` | Replaces `LimelightHelpers.java`. It uses a `Limelight` object with `readAcceptedPoseEstimates(PoseEstimateType.MT2_WPIBLUE)`, built-in filtering and std devs, and `Limelight.setSharedRobotOrientation(yawDeg)`. **Systemcore runs vision on USB cameras itself** (`Limelight.SYSTEMCORE_USB0..3`). |
| PathPlannerLib | 2027.0.0-alpha-4.1 | — |
| AdvantageKit | v27.0.0-alpha-5 to alpha-7 | Optional. Gives replay and good logging. |
| REVLib | 2027.0.0-alpha-7 | — |
| PhotonLib | latest dev release | — |
| YAGSL / YAMS | 2026.11.06 | — |
| **maple-sim** | **no confirmed 2027 build** | 6647 uses a local `libs/maplesim-aerodynamics5.jar` plus dyn4j. Keep sim working without it (a `Robot.isSimulation() && MAPLE_ENABLED` gate), or wait for a 2027 release. |

Also: AprilTag and CameraServer are vendordeps now. Add them only if you use them directly.

---

## 6. Systemcore hardware facts (SystemcoreTesting README)

- 5 CAN buses, `can_s0` to `can_s4`. Motioncore buses are `can_d0`… `CANPort` has both, which is why CAN classes take a `CANPort`.
- **Smart IO** replaces DIO, analog and PWM headers. The `DigitalInput` channel numbers are not
  the same as roboRIO DIO numbers (1678 moved its beam breaks and button to new numbers). On
  **beta and production units the IO pins are pull-up**, like the roboRIO. Alpha units were
  pull-down. Re-check every limit switch and beam-break polarity.
- **I2C pinout differs from the roboRIO.** SCL and SDA are swapped, so REV I2C cables need
  modifying. It matches the Qwiic and Control Hub pinout.
- **Onboard IMU** (`org.wpilib.hardware.imu.OnboardIMU`) with mount orientation. A Pigeon 2 is
  still fine for CTRE swerve.
- **USB storage mounts at `/U`, `/V`.** Log there: `DataLogManager.start("/U")`, as 1678 does.
  Avoid USB 3 drives on alpha and beta units, and format drives with an **MBR** partition map.
  WPILib alpha 8 periodically checks for USB and moves logs there.
- Power: battery voltage straight in, never through a regulator such as the VRM. Use 18 AWG.
- Web UI at `http://robot.local`. WiFi AP IP `172.30.0.1`. USB IP `172.26.0.1` (Windows) or
  `172.27.0.1` (Linux/macOS). Default user and password are both `systemcore`.
- Elastic and AdvantageScope Lite can run **on the Systemcore** as packages.
- Real-time priorities: the CAN HAL thread runs at 50 and the Notifier at 40. Both teams call
  `Threads.setCurrentThreadPriority(true, 4)` in `robotPeriodic`. Keep any RT priority **below 40**,
  and measure loop time before and after.
- Driver Station: the **2027 FIRST Driver Station** is multi-platform. It shows Alerts and OpModes,
  and needs image 10+. The NI DS still works with current images. At off-season events, ask
  whether their FMS works with the new DS.

---

## 7. Silent breaking changes (compile fine, behave differently)

1. **`Rotation2d.getRadians()`, `getDegrees()` and `getRotations()` now WRAP** (to ±π). Code that
   stored multi-turn angles in a `Rotation2d` (turret, hood, intake-deploy setpoints like 380°)
   breaks silently. Use `Angle` or a `double`.
2. **Gamepad default deadband** (§ 3.5). The drive feels different.
3. **Nanosecond raw timestamps** (§ 3.7).
4. `Rotation2d` interpolation no longer clamps `t`, and `Rotation3d` interpolation is now slerp.
5. `MathUtil.interpolate` and `inverseInterpolate` now extrapolate outside [0, 1].
6. `PoseEstimator` scales transforms instead of twists, so vision fusion behaves slightly differently. Re-tune the std devs.
7. **Kraken X60 `DCMotor` constants were updated** from CTRE lab data (alpha 8). Sim gains tuned
   against the old constants will shift.
8. `Translation2d.getAngle()` returns an `Optional`. A zero vector has no angle, so handle that
   case explicitly.

---

## 8. What the 1678 C2025-SystemCore repo can and cannot teach you

**Use it for:** what to rename for the Systemcore deploy target, CAN bus naming (`can_s0`), Smart
IO port re-mapping, Phoenix 6 `CANdle` (`SolidColor`, `RGBWColor`, `ControlRequest`) after moving
off Phoenix 5, the CANdi beam-break pattern (one CANdi shared by several IO objects), USB logging
to `/U`, and CI with `./gradlew build` plus `spotlessCheck` on every push.

**Don't copy blindly:**
- It's **alpha 2**. It still uses `edu.wpi.first.*`, `SmartDashboard`, `Sendable`, `robotInit()`,
  `DriverStation.POVDirection` and string CAN buses. All of these are gone in alpha 7+.
- Its Phoenix (`25.90.0-alpha-1`) uses `boolean[] followerOpposeMain`. Your 26.x code already
  moved to `MotorAlignmentValue[]`, which is the current API.
- Intermediate commits contain bugs that were fixed later (for example, a CANdi channel mix-up in
  `03af529`, fixed in `5f04c8e`). Copy from their latest `main`, never from a mid-PR commit.
- It hard-codes `isComp = false` / `isOmega = true`.
