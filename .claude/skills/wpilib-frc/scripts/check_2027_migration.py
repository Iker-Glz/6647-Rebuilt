#!/usr/bin/env python3
"""Scan an FRC Java robot project for 2026-isms that must change for WPILib 2027 / Systemcore,
plus the command-based anti-patterns from references/command-based-rules.md.

READ-ONLY: it never edits files. Standard library only.

    python3 check_2027_migration.py <project-root> [--json] [--max-lines N]

Exit code is 0 unless the project root is invalid. This is a report, not a gate.
Rules reflect WPILib 2027 alpha 8 / allwpilib main on 2026-11-13 (see references/migration-2027.md).
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

# --------------------------------------------------------------------------------------------
# Rules
# --------------------------------------------------------------------------------------------


@dataclass
class Rule:
    id: str
    category: str
    pattern: re.Pattern
    advice: str
    severity: str = "change"  # change | removed | review | bug
    summary_only: bool = False  # print per-file counts instead of every line


def R(rid, cat, pat, advice, severity="change", summary_only=False, flags=0):
    return Rule(rid, cat, re.compile(pat, flags), advice, severity, summary_only)


JAVA_RULES: list[Rule] = [
    # ---- packages / bulk (the VS Code importer handles most of these) ----
    R("PKG", "Packages", r"^\s*import\s+(static\s+)?edu\.wpi\.first\.",
      "edu.wpi.first.* -> org.wpilib.* (alpha 5). Let the VS Code importer rewrite it, then fix leftovers.",
      summary_only=True),
    # ---- telemetry ----
    R("SD", "Telemetry", r"\bSmartDashboard\s*\.\s*(put|get|set)\w*\s*\(",
      "SmartDashboard removed (alpha 7). put* -> Telemetry.log / TelemetryTable.log; get* -> Tunables.addX(...).get().",
      severity="removed", summary_only=True),
    R("SENDABLE", "Telemetry", r"\b(initSendable|SendableBuilder|implements\s+Sendable|SendableRegistry)\b",
      "Sendable removed (alpha 7). Replace with outputTelemetry() logging to a TelemetryTable (migration § 4.1).",
      severity="removed"),
    R("CHOOSER", "Telemetry", r"\bSendableChooser\b",
      "SendableChooser -> org.wpilib.tunable.Selectable + Tunables.publish(name, selectable).", severity="removed"),
    R("SHUFFLE", "Telemetry", r"\bShuffleboard\b", "Shuffleboard removed. Use Telemetry + Elastic.", severity="removed"),
    R("TUNABLENUM", "Telemetry", r"\b(TunableNumber|LoggedTunableNumber)\b",
      "Replace with org.wpilib.tunable.Tunables.addDouble(key, default) (TunableDouble).", summary_only=True),
    # ---- robot lifecycle ----
    R("ROBOTINIT", "Robot lifecycle", r"\bvoid\s+robotInit\s*\(",
      "robotInit() removed (alpha 5). Move its body into the Robot() constructor.", severity="removed"),
    R("TESTMODE", "Robot lifecycle", r"\bvoid\s+test(Init|Periodic|Exit)\s*\(",
      "Test mode renamed to Utility: utilityInit/utilityPeriodic/utilityExit.", severity="change"),
    R("ISTEST", "Robot lifecycle", r"\bisTest(Enabled)?\s*\(", "isTest() -> RobotState.isUtility()."),
    # ---- commands ----
    R("SCHEDULE", "Commands", r"\.\s*schedule\s*\(\s*\)",
      "Command.schedule() deprecated (alpha 2). Use CommandScheduler.getInstance().schedule(cmd); never inside execute/periodic (rule R1)."),
    R("WAITSEC", "Commands", r"\bCommands\s*\.\s*waitSeconds\s*\(", "Commands.waitSeconds(s) -> Commands.wait(s)."),
    R("CTRLCMDS", "Commands",
      r"\b(PIDCommand|ProfiledPIDCommand|PIDSubsystem|ProfiledPIDSubsystem|TrapezoidProfileCommand|TrapezoidProfileSubsystem|RamseteCommand|SwerveControllerCommand|MecanumControllerCommand)\b",
      "Removed from Commands v2 in 2027. Inline the controller in a subsystem/command.", severity="removed"),
    # ---- driver station / time ----
    R("DSALLIANCE", "DriverStation", r"\bDriverStation\s*\.\s*(getAlliance|getMatchTime|getLocation|getGameSpecificMessage|getMatchNumber|getMatchType|getEventName)\s*\(",
      "Moved to org.wpilib.driverstation.MatchState (getGameSpecificMessage -> MatchState.getGameData)."),
    R("DSSTATE", "DriverStation", r"\bDriverStation\s*\.\s*(isEnabled|isDisabled|isAutonomous|isAutonomousEnabled|isTeleop|isTeleopEnabled|isTest|isEStopped)\s*\(",
      "Moved to org.wpilib.driverstation.RobotState (isTest -> isUtility)."),
    R("ALLIANCEENUM", "DriverStation", r"\bAlliance\s*\.\s*(Red|Blue)\b",
      "Alliance is org.wpilib.driverstation.Alliance with RED/BLUE (ALL_CAPS)."),
    R("FPGA", "Time", r"\bgetFPGATimestamp\s*\(", "Timer.getFPGATimestamp() -> Timer.getMonotonicTimestamp() (seconds).",
      summary_only=True),
    R("RAWTIME", "Time", r"\b(RobotController\s*\.\s*getFPGATime|RobotController\s*\.\s*getTime|getMonotonicTime)\s*\(",
      "Raw integer timestamps are NANOSECONDS in 2027 (were microseconds). Check every /1e6.", severity="review"),
    # ---- math / kinematics ----
    R("CHASSIS", "Kinematics", r"\bChassisSpeeds\b", "ChassisSpeeds -> ChassisVelocities (vx, vy, omega).",
      summary_only=True),
    R("CHASSISFIELDS", "Kinematics", r"\b(vxMetersPerSecond|vyMetersPerSecond|omegaRadiansPerSecond)\b",
      "Fields renamed: vx, vy, omega."),
    R("CHASSISCONV", "Kinematics", r"\b(fromRobotRelativeSpeeds|fromFieldRelativeSpeeds)\b",
      "Use instance methods speeds.toFieldRelative(heading) / toRobotRelative(heading)."),
    R("MODSTATE", "Kinematics", r"\bSwerveModuleState\b|\bspeedMetersPerSecond\b",
      "SwerveModuleState -> SwerveModuleVelocity (field 'velocity'). Phoenix swerve types follow CTRE's 2027 API."),
    R("TRAJ", "Trajectory", r"\.\s*(poseMeters|timeSeconds)\b|\bgetTotalTimeSeconds\s*\(",
      "Trajectory API renamed/rewritten (alpha 2 then alpha 7/8). Re-check against installed WPILib."),
    R("SIMNAMES", "Simulation", r"\b(getAngleRads|getVelocityRadPerSec|getPositionMeters|getVelocityMetersPerSecond|getCurrentDrawAmps|getAngularVelocityRPM)\s*\(",
      "Sim getters lost unit suffixes: getAngle/getVelocity/getPosition/getCurrentDraw; RPM getter removed."),
    R("CONSTS", "Constants ALL_CAPS",
      r"\b(Rotation2d\s*\.\s*k(Zero|Pi|CW_90deg|CCW_90deg)|(Translation2d|Translation3d|Pose2d|Pose3d|Rotation3d|Transform2d|Transform3d|Twist2d)\s*\.\s*kZero)\b",
      "WPILib constants are ALL_CAPS: ZERO, PI, CW_90DEG, CCW_90DEG."),
    R("ROTWRAP", "Silent change", r"\.\s*(getRadians|getDegrees|getRotations)\s*\(\s*\)",
      "Rotation2d getters now WRAP. Anywhere a multi-turn angle lives in a Rotation2d, use Angle/double.",
      severity="review", summary_only=True),
    R("TRANSANGLE", "Silent change", r"\bTranslation2d\b.*\.\s*getAngle\s*\(\s*\)",
      "Translation2d.getAngle() returns Optional<Rotation2d> in 2027.", severity="review"),
    R("COPYSIGN", "Math", r"\bcopySignPow\b", "MathUtil.copySignPow -> copyDirectionPow."),
    R("POSEEXP", "Math", r"\.\s*exp\s*\(\s*\w*[Tt]wist", "Pose.exp(twist) -> pose.plus(twist.exp())."),
    # ---- HID ----
    R("PS5", "HID", r"\b(Command)?PS5Controller\b", "PS5Controller -> DualSenseController / CommandDualSenseController."),
    R("XBOXBACK", "HID", r"\b\w*(driver|operator|controller|xbox|gamepad|joystick)\w*\s*\.\s*(back|start)\s*\(\s*\)",
      "Xbox back()/start() -> view()/menu().", flags=re.IGNORECASE),
    R("POVENUM", "HID", r"\bPOVDirection\s*\.\s*(Up|Down|Left|Right|Center|UpRight|UpLeft|DownRight|DownLeft)\b",
      "POVDirection values are ALL_CAPS (UP, UP_RIGHT...) in org.wpilib.driverstation.POVDirection."),
    R("DSPOV", "HID", r"\bDriverStation\s*\.\s*POVDirection\b", "POVDirection moved to org.wpilib.driverstation.POVDirection."),
    R("RUMBLE", "HID", r"\bRumbleType\s*\.\s*k\w+", "Enum constants are ALL_CAPS in 2027 (check exact RumbleType names)."),
    # ---- alerts ----
    R("ALERT", "Alerts", r"\bAlertType\s*\.\s*k(Error|Warning|Info)\b|\bnew\s+Alert\s*\(",
      "Alert moved to org.wpilib.util.Alert: new Alert([group,] id, text, Alert.Level.HIGH|MEDIUM|LOW)."),
    # ---- hardware ----
    R("REMOVEDHW", "Hardware",
      r"\bnew\s+(Relay|AnalogOutput|AnalogGyro|ADXRS450_Gyro|ADIS16448_IMU|ADIS16470_IMU|ADXL345_I2C|ADXL345_SPI|Ultrasonic|AnalogTrigger|Servo|Jaguar|Talon|VictorSP|MotorControllerGroup|SPI)\s*\(",
      "Not supported on Systemcore / removed in 2027.", severity="removed"),
    R("PWMMC", "Hardware", r"\b(PWMSparkMax|PWMTalonFX|PWMVictorSPX|Spark|SparkMini)\b\s*\w*\s*=?\s*new\b",
      "PWM motor controllers moved to org.wpilib.drivers.motor.*; set() -> setThrottle().", severity="review"),
    R("CANSTR", "CAN", r"\bnew\s+(TalonFX|TalonFXS|CANcoder|Pigeon2|CANdle|CANrange|CANdi|TalonSRX|VictorSPX)\s*\([^;]*,\s*(\"[^\"]*\"|[\w.]*\.bus\b|[\w.]*[Bb]us(Name)?\b)",
      "Phoenix 6 removed String-bus constructors for 2027. Pass a CANBus: new CANBus(CANPort.CAN_S0) or new CANBus(\"canivore\")."),
    R("RIOBUS", "CAN", r"\"rio\"|new\s+CANBus\s*\(\s*\"\"",
      "roboRIO bus name. Systemcore has can_s0..can_s4: new CANBus(CANPort.CAN_Sx); spread devices over buses."),
    R("PHX5", "CAN", r"\bimport\s+com\.ctre\.phoenix\.(?!6)",
      "Phoenix 5 is unavailable on Systemcore. Move to Phoenix 6 equivalents (e.g. CANdle -> phoenix6 CANdle).",
      severity="removed"),
    R("SERIAL", "Hardware", r"getenv\s*\(\s*\"serialnum\"", "roboRIO serial number not available. Use a deploy-dir marker file or Smart IO jumper."),
    R("BROWNOUT", "Hardware", r"\bsetBrownoutVoltage\b", "Brownout API changed on Systemcore (removed at alpha 2, reworked alpha 7). Verify.", severity="review"),
    R("LLHELPERS", "Vision", r"\bLimelightHelpers\b",
      "2027: LimelightLib 2 vendordep (Limelight object, readAcceptedPoseEstimates, setSharedRobotOrientation).",
      summary_only=True),
    R("APRILTAG", "Vision", r"\b(AprilTagFields|CameraServer|edu\.wpi\.first\.apriltag)\b",
      "AprilTag & CameraServer are vendordeps in 2027; AprilTagFields is part of org.wpilib.fields.Fields."),
    # ---- team-specific known pitfalls ----
    R("ZEROCTOR", "Known pitfall", r"\bresetStartingPosition\s*\(\s*\)\s*;",
      "Position zeroed by assumption (no homing / absolute sensor). Wrong if the mechanism isn't on its stop at boot.",
      severity="review"),
]

CONTEXT_RULES_DOC = {
    "R1": "Scheduling a command inside execute()/periodic(): it runs every loop and leaks (command-based-rules R1).",
    "R2": "addRequirements() inside initialize(): too late, the scheduler already checked requirements (R2).",
    "R3": "Command created and dropped (never scheduled): it does nothing (R3).",
    "R12": "Console printing inside a per-loop method: causes loop overruns (R12).",
}

HOT_METHODS = re.compile(
    r"\bvoid\s+(execute|periodic|robotPeriodic|teleopPeriodic|autonomousPeriodic|disabledPeriodic|simulationPeriodic|outputTelemetry)\s*\("
)
INIT_METHOD = re.compile(r"\bvoid\s+initialize\s*\(")
DROPPED_CMD = re.compile(r"^\s*new\s+\w*(Command|Group)\s*\(.*\)\s*;\s*(//.*)?$")
PRINT = re.compile(r"\bSystem\s*\.\s*(out|err)\s*\.\s*print")

# --------------------------------------------------------------------------------------------


@dataclass
class Finding:
    rule: str
    category: str
    severity: str
    file: str
    line: int
    text: str
    advice: str


@dataclass
class Report:
    findings: list[Finding] = field(default_factory=list)
    summary_counts: dict = field(default_factory=lambda: defaultdict(lambda: defaultdict(int)))
    project: list[str] = field(default_factory=list)


def strip_comment(line: str, in_block: bool) -> tuple[str, bool]:
    """Remove // and /* */ comments (approximate; ignores comment markers inside strings)."""
    out = []
    i = 0
    while i < len(line):
        if in_block:
            end = line.find("*/", i)
            if end == -1:
                return "".join(out), True
            i = end + 2
            in_block = False
            continue
        if line.startswith("//", i):
            break
        if line.startswith("/*", i):
            in_block = True
            i += 2
            continue
        out.append(line[i])
        i += 1
    return "".join(out), in_block


def scan_java(path: Path, root: Path, rep: Report) -> None:
    rel = str(path.relative_to(root))
    try:
        lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError as e:
        rep.project.append(f"Could not read {rel}: {e}")
        return

    # Field and method with the same name (e.g. `static boolean isRedAlliance;` + `isRedAlliance()`):
    # call sites silently pick one or the other.
    text = "\n".join(lines)
    fields = dict()
    for m in re.finditer(r"^\s*(?:public|protected|private)?\s*static\s+(?:final\s+)?\w[\w<>\[\]]*\s+(\w+)\s*(?:=[^;]*)?;", text, re.M):
        fields.setdefault(m.group(1), text[: m.start(1)].count("\n") + 1)
    for m in re.finditer(r"^\s*(?:public|protected|private)?\s*static\s+\w[\w<>\[\]]*\s+(\w+)\s*\(", text, re.M):
        name = m.group(1)
        if name in fields:
            rep.findings.append(Finding("SHADOW", "Known pitfall", "bug", rel, fields[name],
                                        f"static field + static method both named '{name}'",
                                        "A field and a method share a name; callers mix `x` and `x()`. Delete the field."))

    in_block = False
    method_kind = None  # "hot" | "init" | None
    method_name = ""
    depth = 0
    method_depth = None
    prev_end = ""  # last character of the previous non-blank code line

    for n, raw in enumerate(lines, 1):
        code, in_block = strip_comment(raw, in_block)
        if not code.strip():
            continue

        # method context tracking (heuristic brace counting)
        if method_depth is None:
            m = HOT_METHODS.search(code)
            if m:
                method_kind, method_name, method_depth = "hot", m.group(1), depth
            elif INIT_METHOD.search(code):
                method_kind, method_name, method_depth = "init", "initialize", depth

        for rule in JAVA_RULES:
            if rule.pattern.search(code):
                if rule.summary_only:
                    rep.summary_counts[rule.id][rel] += 1
                else:
                    rep.findings.append(
                        Finding(rule.id, rule.category, rule.severity, rel, n, raw.strip(), rule.advice)
                    )

        if method_kind == "hot":
            if re.search(r"\.\s*schedule\s*\(", code):
                rep.findings.append(Finding("R1", "Command anti-pattern", "bug", rel, n, raw.strip(),
                                            f"Inside {method_name}(): " + CONTEXT_RULES_DOC["R1"]))
            if PRINT.search(code):
                rep.findings.append(Finding("R12", "Command anti-pattern", "review", rel, n, raw.strip(),
                                            f"Inside {method_name}(): " + CONTEXT_RULES_DOC["R12"]))
        if method_kind == "init" and re.search(r"\baddRequirements\s*\(", code):
            rep.findings.append(Finding("R2", "Command anti-pattern", "bug", rel, n, raw.strip(),
                                        CONTEXT_RULES_DOC["R2"]))
        # A standalone statement: balanced parens and the previous code line ended a statement.
        if (DROPPED_CMD.search(raw) and code.count("(") == code.count(")")
                and prev_end in (";", "{", "}", "")):
            rep.findings.append(Finding("R3", "Command anti-pattern", "bug", rel, n, raw.strip(),
                                        CONTEXT_RULES_DOC["R3"]))

        prev_end = code.rstrip()[-1:] if code.strip() else prev_end
        depth += code.count("{") - code.count("}")
        if method_depth is not None and depth <= method_depth and "}" in code:
            method_kind, method_name, method_depth = None, "", None


def scan_build(root: Path, rep: Report) -> None:
    bg = root / "build.gradle"
    if bg.exists():
        t = bg.read_text(encoding="utf-8", errors="replace")
        m = re.search(r'id\s+"(edu\.wpi\.first\.GradleRIO\w*)"\s+version\s+"([^"]+)"', t)
        if m:
            rep.project.append(f"GradleRIO plugin: {m.group(1)} {m.group(2)}")
            if m.group(2).startswith("2026") or m.group(2).startswith("2025"):
                rep.project.append("  -> 2026/2025 project: import it with 2027 WPILib VS Code (regenerates build.gradle).")
        checks = [
            (r"RoboRIO|roborio", "roboRIO deploy target -> Systemcore target (importer)."),
            (r"/home/lvuser", "/home/lvuser -> /home/systemcore (use Filesystem.getDeployDirectory())."),
            (r"VERSION_17|VERSION_21", "Java 17/21 -> Java 25 for 2027."),
            (r"files\(\s*'libs/", "Vendored jar in libs/: needs a 2027-compatible build (e.g. maple-sim)."),
        ]
        for pat, msg in checks:
            if re.search(pat, t):
                rep.project.append(f"build.gradle: {msg}")
    prefs = root / ".wpilib" / "wpilib_preferences.json"
    if prefs.exists():
        try:
            year = json.loads(prefs.read_text()).get("projectYear")
            rep.project.append(f"projectYear: {year}")
        except (ValueError, OSError):
            pass
    vd = root / "vendordeps"
    if vd.is_dir():
        for f in sorted(vd.glob("*.json")):
            try:
                d = json.loads(f.read_text(encoding="utf-8"))
            except (ValueError, OSError):
                rep.project.append(f"vendordep {f.name}: unreadable JSON")
                continue
            name, ver, year = d.get("name"), d.get("version"), str(d.get("frcYear", ""))
            note = ""
            if not year.startswith("2027"):
                note = "  -> NOT a 2027 vendordep: delete and re-add from 2027 sources (migration § 5)."
            if "Phoenix5" in f.name or (name or "").lower().startswith("ctre-phoenix (v5)"):
                note = "  -> Phoenix 5 unavailable on Systemcore."
            rep.project.append(f"vendordep {f.name}: {name} {ver} frcYear={year}{note}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("root", nargs="?", default=".", help="project root (folder with build.gradle)")
    ap.add_argument("--json", action="store_true", help="machine-readable output")
    ap.add_argument("--max-lines", type=int, default=12, help="max lines shown per rule (text mode)")
    args = ap.parse_args()

    root = Path(args.root).resolve()
    if not (root / "src").is_dir():
        print(f"error: {root} has no src/ folder; pass the robot project root", file=sys.stderr)
        return 2

    rep = Report()
    scan_build(root, rep)
    for p in sorted((root / "src").rglob("*.java")):
        if any(part in {"build", "bin", ".gradle"} for part in p.parts):
            continue
        scan_java(p, root, rep)

    if args.json:
        print(json.dumps({
            "project": rep.project,
            "findings": [f.__dict__ for f in rep.findings],
            "summary_counts": {k: dict(v) for k, v in rep.summary_counts.items()},
        }, indent=2))
        return 0

    print(f"# 2027 migration scan: {root}\n")
    print("## Project files")
    for line in rep.project or ["(no build.gradle / vendordeps found)"]:
        print(f"- {line}")

    rules_by_id = {r.id: r for r in JAVA_RULES}
    if rep.summary_counts:
        print("\n## Bulk patterns (counts per file)")
        for rid, files in rep.summary_counts.items():
            total = sum(files.values())
            rule = rules_by_id[rid]
            print(f"\n### [{rid}] {rule.category}: {total} occurrence(s) in {len(files)} file(s)")
            print(f"    {rule.advice}")
            for f, c in sorted(files.items(), key=lambda kv: -kv[1])[:8]:
                print(f"    {c:4d}  {f}")
            if len(files) > 8:
                print(f"    ...  and {len(files) - 8} more file(s)")

    order = {"bug": 0, "removed": 1, "change": 2, "review": 3}
    grouped = defaultdict(list)
    for f in rep.findings:
        grouped[(f.rule, f.category, f.severity, f.advice if f.rule not in CONTEXT_RULES_DOC else CONTEXT_RULES_DOC[f.rule])].append(f)
    print("\n## Line findings (bugs first)")
    for (rid, cat, sev, advice), items in sorted(grouped.items(), key=lambda kv: (order.get(kv[0][2], 9), kv[0][1])):
        print(f"\n### [{sev.upper()}] {rid} {cat}: {len(items)}")
        print(f"    {advice}")
        for f in items[: args.max_lines]:
            snippet = f.text if len(f.text) <= 110 else f.text[:107] + "..."
            print(f"    {f.file}:{f.line}  {snippet}")
        if len(items) > args.max_lines:
            print(f"    ... {len(items) - args.max_lines} more (use --max-lines or --json)")

    n_bug = sum(1 for f in rep.findings if f.severity == "bug")
    print(f"\n## Totals: {len(rep.findings)} line findings ({n_bug} likely bugs), "
          f"{sum(sum(v.values()) for v in rep.summary_counts.values())} bulk occurrences.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
