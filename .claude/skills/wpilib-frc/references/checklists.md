# Checklists

## Kickoff week (new season repo)

**Day 0, before kickoff (do it now):**
- [ ] Install the current 2027 WPILib (alpha or beta) and run a blank project on a Systemcore.
- [ ] Flash the Systemcore to the newest image. Set the team number at `http://robot.local`.
- [ ] Install the 2027 Driver Station, Tuner X Preview, Choreo GUI 2027, Elastic 2027 and AdvantageScope 2027.
- [ ] Migrate **the 2026 robot code** to 2027 on a branch, using `migration-2027.md`. It's the best
      rehearsal you can get, and it gives you a migrated `frc.lib` to copy on kickoff day.
- [ ] Decide on these, and write each decision in the repo README:
  - Commands v2 or v3. Recommendation for this season: **v2**. Try v3 on a test bot.
  - Logging: plain `Telemetry` + DataLog, or AdvantageKit v27.
  - Vision: LimelightLib 2 on Limelight cameras, or Systemcore USB cameras.
  - CAN layout: which devices go on which `can_sN` bus, and whether you keep a CANivore.

**Kickoff day to day 3:**
- [ ] New repo from the 2027 "Command Robot" template, Java, team 6647.
- [ ] Copy the migrated `frc.lib`. Delete game-specific leftovers (`FieldLayout` reef code, the
      `Shooter` algae and coral constants, and similar).
- [ ] Add the vendordeps (CTRE, Choreo, Limelight, plus anything else) from the 2027 sources.
- [ ] Add `templates/Robot2027.java.txt`, `AllianceUtil` and `Ports` with `CANBus` objects.
- [ ] Add CI (`templates/github-build.yml.txt`) and a formatter. Protect `main`: require a PR with
      a green build.
- [ ] Generate swerve with Tuner X (2027). Drive the robot in sim, then on the real chassis.
- [ ] Put the new game's `FieldConstants` in `frc.robot.field`, along with the AprilTag layout from `Fields`.

**Week 1–2:**
- [ ] One subsystem per programmer, built from the templates, each with a working sim.
- [ ] Superstructure skeleton with named states and commands.
- [ ] Logging to USB verified: pull a `.wpilog` and open it in AdvantageScope.
- [ ] Autos: one Choreo auto runs in sim on both alliances.

## Pre-event code review (run this before every competition)

Correctness:
- [ ] `./gradlew build` is green, and CI is green on the branch you will deploy.
- [ ] `python3 .claude/skills/wpilib-frc/scripts/check_2027_migration.py .` finds nothing
      unexpected (once you're on 2027).
- [ ] Search for `.schedule()`: there must be none inside `execute`, `periodic` or loops.
- [ ] Search for `addRequirements` inside `initialize()`: there must be none.
- [ ] Search for lines that create a command and drop it, such as `new XCommand(...);` on its own line.
- [ ] Search for test leftovers: `para probar`, `test`, `TODO`, `hardcode`, and commented-out real values.
- [ ] Alliance: one source of truth, refreshed while disabled. In sim, run **teleop and every
      auto on Red and Blue**.
- [ ] Every absolute sensor reads the expected value with the robot in its starting configuration
      (power-cycle the robot to check).
- [ ] Auto chooser default is a safe auto (or "Nothing"), and the selection persists after a code restart.

Hardware and config:
- [ ] Every CAN device appears in Tuner X, firmware matches the vendordep, and no IDs collide.
- [ ] CAN bus utilization is under about 70% on every bus (check in Tuner X).
- [ ] Current limits are set on every motor. Stator limits are enabled on the real robot.
- [ ] Brake mode is applied on disable for arms and elevators, and coast is available via a button for the pit.

Logging and debugging:
- [ ] DataLog starts on USB (`/U` on Systemcore), the USB drive is plugged in and MBR-formatted, and
      there is space on it.
- [ ] Command lifecycle logging is on.
- [ ] Loop time stays under 20 ms in AdvantageScope (`LoggedTracer` breakdown). There are no
      `System.out.println` calls in hot paths.

## Pre-match (pit, 2 minutes)

- [ ] Battery above 12.5 V at rest, with the correct robot code version deployed (tag or commit
      shown on the dashboard).
- [ ] The DS shows no Alerts: no disconnected motors, cameras or controllers.
- [ ] Auto selected on the dashboard, and the start pose preview on the field matches the robot.
- [ ] Vision: each camera shows "Pose Stable" (or accepted estimates) while the robot is on the field.
- [ ] Mechanisms in their starting configuration, and the encoders reading their start values.
- [ ] Controllers on the right ports (0 driver, 1 operator), and the gamepad type matches the code.

## After every match (1 minute)

- [ ] Save the `.wpilog` (and `.hoot`). Name it by match number.
- [ ] Write down anything weird with a timestamp, so the programmers can find it in the log.
