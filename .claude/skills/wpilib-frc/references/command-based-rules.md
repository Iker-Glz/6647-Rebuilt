# Command-based rules (Commands v2), with real examples from 6647 code

The examples use the 2026 package names. The rules don't change in 2027 (`org.wpilib.command2`).
Every "Bad" block below is real team code: either the August snapshot (`6647-Rebuilt`) or the
current repo (`elevator`, Oct 2026). R1 and R2 were later fixed in `elevator`, and the fix is shown
in each rule. Keep it that way.

## Contents
1. How the scheduler actually works (5 facts)
2. Rules with bad and good examples
3. Patterns to use
4. Debugging a misbehaving mechanism

---

## 1. How the scheduler actually works

1. `CommandScheduler.run()` runs once per loop (every 20 ms). It polls triggers, runs
   `periodic()` for every subsystem, then `execute()` for every scheduled command, then
   `isFinished()` and `end()`.
2. **Requirements are checked when you schedule the command.** If command B requires subsystem S
   and command A already holds S, scheduling B interrupts A (unless A uses `kCancelIncoming`). The
   scheduler reads `getRequirements()` **at schedule time**, before `initialize()`.
3. A command instance can only run once at a time. Command **factories** (`x.deployCommand()`)
   return a **new** instance on every call.
4. `whileTrue(cmd)` schedules `cmd` once on the rising edge and cancels it on the falling edge.
   It does **not** re-run it every loop.
5. When the robot is disabled, the scheduler cancels every command that doesn't
   `runsWhenDisabled()`. A leaked command can live until the next disable.

## 2. Rules

### R1. Never schedule from `execute()`, `periodic()` or a loop

**Bad** (August `IntakeCommand.execute()`, FUELING case; the same thing was in
`ShootCommand.execute()`. It was fixed in `elevator` by composing `pulseCommand()` with
`.alongWith(...)` in the bindings):
```java
case FUELING:
    ...
    IntakeDeploy.mInstance.pulseCommand().schedule();   // runs 50 times per second while held
```
What happens: a new `pulseCommand` is scheduled on every loop. Because of R2 (below), none of them
hold IntakeDeploy, so they don't cancel each other. Hold the trigger for 3 s and you have
around 150 copies, each flipping the setpoint between DEPLOY and PULSE on its own timer. They keep
running after you release the trigger, until the robot is disabled. The result is an intake
deploy that jitters or sits between positions, and a "retract" that gets overridden.

**Good:** compose the pulse into the command itself, so the scheduler manages one lifetime:
```java
// IntakeDeploy
public Command pulseCommand() {
  return Commands.repeatingSequence(
          setpointCommand(DEPLOY), Commands.waitSeconds(1.2),
          setpointCommand(PULSE),  Commands.waitSeconds(1.2))
      .finallyDo(() -> applySetpoint(DEPLOY))
      .withName("IntakeDeploy/Pulse");
}

// Superstructure
public Command feed() {
  return Commands.parallel(
          Intake.mInstance.setpointCommand(Intake.INTAKING),     // or followSetpointCommand
          IndexerTubes.mInstance.setpointCommand(IndexerTubes.FUELING),
          ShooterIndexer.mInstance.setpointCommand(ShooterIndexer.SHOOTING),
          IntakeDeploy.mInstance.pulseCommand())
      .finallyDo(this::idleFeedPath)
      .withName("Superstructure/Feed");
}
```
(In 2027, use `Commands.wait(...)` instead of `waitSeconds`.)

### R2. Declare requirements in the constructor or factory, never in `initialize()`

**Bad** (`IntakeDeploy.pulseCommand()`):
```java
return new Command() {
  @Override public void initialize() {
    addRequirements(IntakeDeploy.this);   // too late: the scheduler already checked requirements
```
**Good:** build it from the subsystem's factories (`runOnce`, `run`, `startEnd`, `runEnd`). Those
require the subsystem automatically. For an anonymous `Command`, call `addRequirements` in an
instance initializer block or in the constructor.

### R3. A command that is never scheduled does nothing

**Bad** (`Robot.autonomousExit()`):
```java
new IntakeCommand(IntakeCommand.Action.IDLE);   // creates an object, then the GC eats it
```
**Good:** call the subsystems directly (`Intake.mInstance.setState(IDLE); ...`), as 1678 does in
`autonomousExit`. Or schedule the command with `CommandScheduler.getInstance().schedule(...)`.

### R4. A command must not schedule a command that requires its own subsystems

**Bad** (`IntakeCommand` requires IntakeDeploy, and SAVE schedules `retractCommand()`, which
also requires IntakeDeploy): scheduling the child **interrupts the parent**. It happens to "work"
for a one-shot retract, but nobody reading the code can tell that it does.
**Good:** make SAVE its own binding: `driver.leftBumper().onTrue(IntakeDeploy.mInstance.retractCommand())`.

### R5. No side effects when the factory is called

**Bad:**
```java
public Command deployCommand() {
  SmartDashboard.putString("IntakeDeploy/StringState", "DEPLOY");  // runs when the BINDING is created
  return setpointCommandWithWait(DEPLOY).andThen(setpointCommand(IDLE));
}
```
**Good:** put it inside the command (`runOnce(() -> state = "DEPLOY")`), or better, log the actual
setpoint or mode in `outputTelemetry()`.

### R6. Read dashboard values when the command starts

**Bad** (August `AutoModeBase.prepRoutine`; in `elevator` the delay was commented out
instead of fixed): `new WaitCommand(SmartDashboard.getNumber("AutoDelay", 0))`. This reads the
delay once, when the auto object is built.
**Good:** `Commands.defer(() -> Commands.waitSeconds(autoDelay.get()), Set.of())`, or a
`WaitCommand` built inside `autonomousInit()`.

### R7. A subsystem's `periodic()` must not steer other subsystems

**Bad:** `Hood.periodic()` decides its setpoint from `Shooter.mInstance.getState()`. Every
subsystem `periodic()` also re-applies its setpoint every loop (fine with Phoenix's request dedup,
but it fights any command that tries to move the hood).
**Good:** the hood has a default command (`followSetpointCommand(() -> hoodSetpointFromCalculator())`),
and Superstructure decides when to aim. `periodic()` is for reading sensors and logging.

### R8. Use one alliance source and refresh it while disabled

**Bad** (`elevator`): `RobotConstants` has a correct method `isRedAlliance()`, but it also kept
a field `isRedAlliance` that is always `false`. They share a name, so `isRedAlliance` and
`isRedAlliance()` look almost identical in a review. `Shift.wonAuto()` uses the field, so on red the
hub-active gate on shooting is inverted. A third source, `AllianceFlipUtil.shouldFlip()`, reads the
DS directly.
**Good:** `templates/AllianceUtil.java.txt`: one `isRed()`, refreshed in `disabledPeriodic()`
(and `autonomousInit()`), and used everywhere. **Delete** the old field instead of adding a
method next to it, so the compiler finds every caller for you.

### R9. Default commands, not `periodic()` state machines, for continuous behavior

The default command runs whenever no other command holds the subsystem. Use it for "idle", "hold
position" or "track target". Then a button binding naturally interrupts it, and it resumes
afterwards.

### R10. Name every command

`.withName("Superstructure/Feed")`. Without names, logs show "SequentialCommandGroup". Commands
v3 makes names mandatory.

### R11. `asProxy()` is a smell

`ParallelDeadlineGroup(new WaitCommand(2), Shoot.get()).asProxy()` inside autos usually means
the requirements are tangled. Use proxies only to let a long-running group give up a subsystem
it doesn't need for the whole duration. Write down why.

### R12. Don't block the loop

No `Thread.sleep`, no `while` loops waiting on sensors, and no `getConfigurator().apply()` in
`periodic()` or `execute()` (it can block up to 100 ms per device).

## 3. Patterns to use

```java
// Hold-to-run with cleanup
driver.leftTrigger(0.1).whileTrue(Superstructure.mInstance.intake());

// Wait for a mechanism, then continue
Commands.sequence(
    Hood.mInstance.setpointCommandWithWait(Hood.SUBWOOFER),
    Commands.waitUntil(Shooter.mInstance::spunUp),
    Superstructure.mInstance.feed().withTimeout(1.0));

// Trigger from state, not from a button
new Trigger(Indexer.mInstance::hasPiece).onTrue(driverRumble.pulse(...));

// Run while disabled (pose reset, LEDs)
Commands.runOnce(() -> Drive.mInstance.resetPose(p)).ignoringDisable(true);

// Choose at runtime without creating commands every loop
Commands.either(shootCmd, passCmd, Superstructure.mInstance::inShootingZone);
Commands.select(Map.of(Mode.A, a, Mode.B, b), this::getMode);
Commands.defer(() -> buildPathTo(target()), Set.of(Drive.mInstance));
```

## 4. Debugging a misbehaving mechanism

1. Turn on command lifecycle logging (1678's `onCommandInitialize/Finish/Interrupt` → `Commands/All/<name>`).
2. In AdvantageScope or Elastic, find **more than one** active command touching the same mechanism,
   or a command that stays active after you release the button.
3. Log the subsystem's `Setpoint` mode and value every loop. Then a "jitter" shows up as the
   setpoint flipping.
4. Check that the sensor reads correctly at boot. Absolute encoders must not cross their discontinuity point.
5. Reproduce it in sim before you touch gains.
