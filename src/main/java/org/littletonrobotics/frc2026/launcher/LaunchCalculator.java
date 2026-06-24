package org.littletonrobotics.frc2026.launcher;

import lombok.Getter;
import lombok.experimental.ExtensionMethod;

import static org.littletonrobotics.frc2026.launcher.LauncherConstants.robotToLauncher;
import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.Mock.LoggedTunableNumber;
import org.littletonrobotics.frc2026.Mock.Logger;
import org.littletonrobotics.frc2026.Mock.RobotState;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;
import org.littletonrobotics.frc2026.util.geometry.Bounds;
import org.littletonrobotics.frc2026.util.geometry.GeomUtil;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import java.util.List;

@ExtensionMethod({GeomUtil.class})
public class LaunchCalculator {
    private static LaunchCalculator instance;

    private static final double loopPeriodSecs = 0.02;

    @Getter private double hoodOffset = 0.0;
    @Getter private double hoodTuneableValue = 4.5;
    @Getter private double flywheelTuneableValue = 100.0;

    // para shoot on the move    
    private final LinearFilter hoodAngleFilter =
            LinearFilter.movingAverage((int) (0.4 / loopPeriodSecs));
    private final LinearFilter driveAngleFilter =
            LinearFilter.movingAverage((int) (1.5 / loopPeriodSecs));

    private double lastHoodAngle = Double.NaN;
    private Rotation2d lastDriveAngle = null;

    public record LaunchingParameters(
            boolean isValid,
            Rotation2d driveAngle,
            AngularVelocity driveVelocity,
            Angle hoodAngle,
            AngularVelocity hoodVelocity,
            AngularVelocity flywheelSpeed,
            Distance distance,
            Distance distanceNoLookahead,
            Time timeOfFlight,
            boolean passing,
            Translation2d target) {}

    public record LaunchPreset(
            LoggedTunableNumber hoodAngleDeg,
            LoggedTunableNumber flywheelSpeed) {}

    public record LaunchParameters(
            double hoodAngleDeg,
            double flywheelSpeedRadS,
            double distanceMeters) {}

    public static final double hubPresetDistance     = 0.96;
    public static final double towerPresetDistance   = 2.5;
    public static final double trenchPresetDistance  = 3.03;
    public static final double outpostPresetDistance = 4.84;
    public static final LaunchPreset hubPreset;
    public static final LaunchPreset towerPreset;
    public static final LaunchPreset trenchPreset;
    public static final LaunchPreset outpostPreset;

    private static final double minDistance;
    private static final double maxDistance;
    private static final double passingMinDistance;
    private static final double passingMaxDistance;
    private static final double phaseDelay;

    private static final Translation2d kGoalPosition =
            new Translation2d(4.623220920562744, 4.031761169433594);
    private static final Translation2d kLeftPassPosition =
            new Translation2d(1, 1); 
    private static final Translation2d kRightPassPosition =
            new Translation2d(1, 7); 

    private static final double hubPassLine =
            FieldConstants.LinesHorizontal.rightBumpStart - Inches.of(10.875).in(Meters);

    private static final Bounds towerBound =
            new Bounds(0, Units.inchesToMeters(46),
                    Units.inchesToMeters(129), Units.inchesToMeters(168));
    private static final Bounds nearHubBound =
            new Bounds(
                    FieldConstants.LinesVertical.neutralZoneNear,
                    FieldConstants.LinesVertical.neutralZoneNear + Units.inchesToMeters(65),
                    FieldConstants.LinesHorizontal.rightBumpStart,
                    FieldConstants.LinesHorizontal.leftBumpEnd);
    private static final Bounds farHubBound =
            new Bounds(
                    FieldConstants.LinesVertical.oppAllianceZone,
                    FieldConstants.fieldLength,
                    FieldConstants.LinesHorizontal.rightBumpStart,
                    FieldConstants.LinesHorizontal.leftBumpEnd);


    private static final InterpolatingTreeMap<Double, Rotation2d> hoodAngleMap =
            new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), Rotation2d::interpolate);
    private static final InterpolatingDoubleTreeMap flywheelSpeedMap =
            new InterpolatingDoubleTreeMap();
    private static final InterpolatingDoubleTreeMap timeOfFlightMap =
            new InterpolatingDoubleTreeMap();

    private static final InterpolatingTreeMap<Double, Rotation2d> passingHoodAngleMap =
            new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), Rotation2d::interpolate);
    private static final InterpolatingDoubleTreeMap passingFlywheelSpeedMap =
            new InterpolatingDoubleTreeMap();
    private static final InterpolatingDoubleTreeMap passingTimeOfFlightMap =
            new InterpolatingDoubleTreeMap();

    private static final List<Double> mapDistances = List.of(
            0.96, 1.16, 1.58, 2.07, 2.37, 2.47, 2.70, 2.94, 3.48, 3.92, 4.35, 4.84);


    static {
        minDistance      = 0.9;
        maxDistance      = 4.9;
        passingMinDistance = 0.0;
        passingMaxDistance = 12.0;
        phaseDelay       = 0.03;

        double globalPlus = 5;
        hoodAngleMap.put(0.96, Rotation2d.fromDegrees(10.0 + globalPlus));
        hoodAngleMap.put(1.16, Rotation2d.fromDegrees(12.0 + globalPlus));
        hoodAngleMap.put(1.58, Rotation2d.fromDegrees(19.0));
        hoodAngleMap.put(2.07, Rotation2d.fromDegrees(22.5));
        hoodAngleMap.put(2.37, Rotation2d.fromDegrees(23.0));
        hoodAngleMap.put(2.47, Rotation2d.fromDegrees(24.0));
        hoodAngleMap.put(2.70, Rotation2d.fromDegrees(25.0));
        hoodAngleMap.put(2.94, Rotation2d.fromDegrees(26.0));
        hoodAngleMap.put(3.48, Rotation2d.fromDegrees(26.0));
        hoodAngleMap.put(3.92, Rotation2d.fromDegrees(29.0));
        hoodAngleMap.put(4.35, Rotation2d.fromDegrees(31.0));
        hoodAngleMap.put(4.84, Rotation2d.fromDegrees(33.0));

        double globaltimes = 1.26;
        flywheelSpeedMap.put(0.96, 150.0 * globaltimes);
        flywheelSpeedMap.put(1.16, 155.0 * globaltimes);
        flywheelSpeedMap.put(1.58, 160.0 * globaltimes);
        flywheelSpeedMap.put(2.07, 165.0 * globaltimes);
        flywheelSpeedMap.put(2.37, 210.0);
        flywheelSpeedMap.put(2.47, 210.0);
        flywheelSpeedMap.put(2.70, 210.0);
        flywheelSpeedMap.put(2.94, 220.0);
        flywheelSpeedMap.put(3.48, 225.0);
        flywheelSpeedMap.put(3.92, 180.0 * globaltimes);
        flywheelSpeedMap.put(4.35, 185.0 * globaltimes);
        flywheelSpeedMap.put(4.84, 190.0 * globaltimes);

        timeOfFlightMap.put(1.38, 0.90);
        timeOfFlightMap.put(1.88, 1.09);
        timeOfFlightMap.put(3.15, 1.11);
        timeOfFlightMap.put(4.55, 1.12);
        timeOfFlightMap.put(5.68, 1.16);

        passingHoodAngleMap.put(5.46, Rotation2d.fromDegrees(38.0));
        passingHoodAngleMap.put(6.62, Rotation2d.fromDegrees(38.0));
        passingHoodAngleMap.put(7.80, Rotation2d.fromDegrees(38.0));

        passingFlywheelSpeedMap.put(5.46, 160.0);
        passingFlywheelSpeedMap.put(6.62, 180.0);
        passingFlywheelSpeedMap.put(7.80, 200.0);

        passingTimeOfFlightMap.put(passingMinDistance, 0.0);
        passingTimeOfFlightMap.put(passingMaxDistance, 0.0);

        hubPreset = new LaunchPreset(
                new LoggedTunableNumber("LaunchCalculator/Presets/Hub/HoodAngle",
                        hoodAngleMap.get(hubPresetDistance).getDegrees()),
                new LoggedTunableNumber("LaunchCalculator/Presets/Hub/FlywheelSpeed",
                        flywheelSpeedMap.get(hubPresetDistance)));
        towerPreset = new LaunchPreset(
                new LoggedTunableNumber("LaunchCalculator/Presets/Tower/HoodAngle",
                        hoodAngleMap.get(towerPresetDistance).getDegrees()),
                new LoggedTunableNumber("LaunchCalculator/Presets/Tower/FlywheelSpeed",
                        flywheelSpeedMap.get(towerPresetDistance)));
        trenchPreset = new LaunchPreset(
                new LoggedTunableNumber("LaunchCalculator/Presets/Trench/HoodAngle",
                        hoodAngleMap.get(trenchPresetDistance).getDegrees()),
                new LoggedTunableNumber("LaunchCalculator/Presets/Trench/FlywheelSpeed",
                        flywheelSpeedMap.get(trenchPresetDistance)));
        outpostPreset = new LaunchPreset(
                new LoggedTunableNumber("LaunchCalculator/Presets/Outpost/HoodAngle",
                        hoodAngleMap.get(outpostPresetDistance).getDegrees()),
                new LoggedTunableNumber("LaunchCalculator/Presets/Outpost/FlywheelSpeed",
                        flywheelSpeedMap.get(outpostPresetDistance)));
    }

    private LaunchCalculator() {
        var nt = edu.wpi.first.networktables.NetworkTableInstance.getDefault()
                .getTable("SmartDashboard");
        nt.getEntry("LaunchCalculator/HoodOffset").setDouble(0.0);
        nt.getEntry("LaunchCalculator/flywheelSpeedMultiplier").setDouble(100.0);
    }

    public static LaunchCalculator getInstance() {
        if (instance == null) instance = new LaunchCalculator();
        return instance;
    }

    public LaunchParameters calculate() {
        hoodTuneableValue = SmartDashboard.getNumber(
                "LaunchCalculator/HoodOffset", hoodTuneableValue);
        flywheelTuneableValue = SmartDashboard.getNumber(
                "LaunchCalculator/flywheelSpeedMultiplier", flywheelTuneableValue);

        Pose2d robotPose = RobotState.getInstance().getEstimatedPose();
        Translation2d goal = AllianceFlipUtil.apply(kGoalPosition);

        double distance = Math.hypot(
                robotPose.getX() - goal.getX(),
                robotPose.getY() - goal.getY());

        double hoodDeg = hoodAngleMap.get(distance).getDegrees() + hoodOffset;
        double flywheelRadS = flywheelSpeedMap.get(distance);

        Logger.recordOutput("LaunchCalculator/DistanceToGoal", distance);
        Logger.recordOutput("LaunchCalculator/HoodAngleDeg", hoodDeg);
        Logger.recordOutput("LaunchCalculator/HoodOffset", hoodOffset);
        Logger.recordOutput("LaunchCalculator/FlywheelRadS", flywheelRadS);
        SmartDashboard.putNumber("LaunchCalculator/DistanceToGoal", distance);

        return new LaunchParameters(hoodDeg, flywheelRadS, distance);
    }

    private LaunchingParameters latestParameters = null;

    public LaunchingParameters getParameters() {
        
        // if (latestParameters != null) return latestParameters;

        // mas acurracy en la pos del robot
        Pose2d estimatedPose = RobotState.getInstance().getEstimatedPose();
        ChassisSpeeds robotRelativeVelocity = RobotState.getInstance().getRobotVelocity();
        estimatedPose = estimatedPose.exp(new Twist2d(
                robotRelativeVelocity.vxMetersPerSecond * phaseDelay,
                robotRelativeVelocity.vyMetersPerSecond * phaseDelay,
                robotRelativeVelocity.omegaRadiansPerSecond * phaseDelay));
        boolean passing =
        estimatedPose.getX()
                 > FieldConstants.LinesVertical.hubCenter;

        
        // cambia el goal si esta pasando bolas o shooteando
        Translation2d target = AllianceFlipUtil.apply(
                passing ? getPassingTarget() : kGoalPosition);
        String stringTarget = passing?"Passed":"Hub";
        SmartDashboard.putString("LaunchCalculator/targetString", stringTarget);
        Pose2d launcherPosition = estimatedPose.transformBy(robotToLauncher.toTransform2d());
        double launcherToTargetDistance = target.getDistance(launcherPosition.getTranslation());

        double launcherVelocityX = RobotState.getInstance().getFieldVelocity().vxMetersPerSecond;
        double launcherVelocityY = RobotState.getInstance().getFieldVelocity().vyMetersPerSecond;

        // time of flight si preguntan para que es el for es para mas especifico osea medir el time of flight varias veces
        double timeOfFlight = passing
                ? passingTimeOfFlightMap.get(launcherToTargetDistance)
                : timeOfFlightMap.get(launcherToTargetDistance);
        Pose2d lookaheadPose = launcherPosition;
        double lookaheadLauncherToTargetDistance = launcherToTargetDistance;

        for (int i = 0; i < 20; i++) {
            timeOfFlight = passing
                    ? passingTimeOfFlightMap.get(lookaheadLauncherToTargetDistance)
                    : timeOfFlightMap.get(lookaheadLauncherToTargetDistance);
            lookaheadPose = new Pose2d(
                    launcherPosition.getTranslation().plus(new Translation2d(
                            launcherVelocityX * timeOfFlight,
                            launcherVelocityY * timeOfFlight)),
                    launcherPosition.getRotation());
            lookaheadLauncherToTargetDistance = target.getDistance(lookaheadPose.getTranslation());
        }

        Pose2d lookaheadRobotPose =
                lookaheadPose.transformBy(robotToLauncher.toTransform2d().inverse());
        Rotation2d driveAngle = getDriveAngleWithLauncherOffset(lookaheadRobotPose, target);
        Logger.recordOutput("LaunchCalculator/LookaheadRobotPose", lookaheadRobotPose);

        double hoodAngle = passing
                ? passingHoodAngleMap.get(lookaheadLauncherToTargetDistance).getRadians()
                : hoodAngleMap.get(lookaheadLauncherToTargetDistance).getRadians();

        // que no se muera al inicio le da un heasding para que no muera
        if (lastDriveAngle == null) lastDriveAngle = driveAngle;
        if (Double.isNaN(lastHoodAngle)) lastHoodAngle = hoodAngle;

        // velocidad para ajustar hood y drive angle para shoot on the move
        double hoodVelocity = hoodAngleFilter.calculate(
                (hoodAngle - lastHoodAngle) / loopPeriodSecs);
        lastHoodAngle = hoodAngle;

        double driveVelocity = driveAngleFilter.calculate(
                driveAngle.minus(lastDriveAngle).getRadians() / loopPeriodSecs);
        lastDriveAngle = driveAngle;

        var flippedPose = AllianceFlipUtil.apply(estimatedPose);
        boolean outsideOfBadBoxes = !(
                towerBound.contains(flippedPose.getTranslation())
                        || nearHubBound.contains(flippedPose.getTranslation())
                        || farHubBound.contains(flippedPose.getTranslation()));

        latestParameters = new LaunchingParameters(
                outsideOfBadBoxes
                        && lookaheadLauncherToTargetDistance >= (passing ? passingMinDistance : minDistance)
                        && lookaheadLauncherToTargetDistance <= (passing ? passingMaxDistance : maxDistance),
                driveAngle,
                RadiansPerSecond.of(driveVelocity),
                Radians.of(hoodAngle + Units.degreesToRadians(hoodOffset)),
                RadiansPerSecond.of(hoodVelocity),
                RadiansPerSecond.of(passing
                        ? passingFlywheelSpeedMap.get(lookaheadLauncherToTargetDistance)
                        : flywheelSpeedMap.get(lookaheadLauncherToTargetDistance)),
                Meters.of(lookaheadLauncherToTargetDistance),
                Meters.of(launcherToTargetDistance),
                Seconds.of(timeOfFlight),
                passing,
                target);

        Logger.recordOutput("LaunchCalculator/TargetPose",
                new Pose2d(target, Rotation2d.kZero));
        Logger.recordOutput("LaunchCalculator/LookaheadPose", lookaheadPose);
        Logger.recordOutput("LaunchCalculator/LookaheadDistance",
                lookaheadLauncherToTargetDistance);

        return latestParameters;
    }

    private static Rotation2d getDriveAngleWithLauncherOffset(
            Pose2d robotPose, Translation2d target) {
        Rotation2d fieldToHubAngle = target.minus(robotPose.getTranslation()).getAngle();
        Rotation2d hubAngle = new Rotation2d(Math.asin(MathUtil.clamp(
                robotToLauncher.getTranslation().getY()
                        / target.getDistance(robotPose.getTranslation()),
                -1.0, 1.0)));
        return fieldToHubAngle.plus(hubAngle).plus(robotToLauncher.getRotation().toRotation2d());
    }

    // para autos xd
    public static Pose2d getStationaryAimedPose(Translation2d robotTranslation, boolean forceBlue) {
        Translation2d target = FieldConstants.Hub.topCenterPoint.toTranslation2d();
        if (!forceBlue) target = AllianceFlipUtil.apply(target);
        return new Pose2d(robotTranslation,
                getDriveAngleWithLauncherOffset(robotTranslation.toPose2d(), target));
    }

    // para autos otravez xd
    public static double getNearestMapDistance(double currentDistance) {
        double nearest = mapDistances.get(0);
        double nearestDelta = Math.abs(currentDistance - nearest);
        for (double d : mapDistances) {
            double delta = Math.abs(currentDistance - d);
            if (delta < nearestDelta) {
                nearest = d;
                nearestDelta = delta;
            }
        }
        return nearest;
    }

    // para autos otravez xd
    public Pose2d getPoseAtNearestMapDistance() {
        Pose2d estimatedPose = RobotState.getInstance().getEstimatedPose();
        Translation2d target = AllianceFlipUtil.apply(kGoalPosition);
        double currentDistance = target.getDistance(estimatedPose.getTranslation());
        double desiredDistance = getNearestMapDistance(currentDistance);

        Translation2d robotToTarget = target.minus(estimatedPose.getTranslation());
        Translation2d targetToRobot = robotToTarget.times(-1.0 / currentDistance * desiredDistance);
        Translation2d goalTranslation = target.plus(targetToRobot);

        return getStationaryAimedPose(goalTranslation, false);
    }

    public static double getMinTimeOfFlight() {
        return timeOfFlightMap.get(minDistance);
    }

    public static double getMaxTimeOfFlight() {
        return timeOfFlightMap.get(maxDistance);
    }

    public double getNaiveTOF(double distance) {
        return timeOfFlightMap.get(distance);
    }

    public void clearLaunchingParameters() {
        latestParameters = null;
    }

    public void incrementHoodAngleOffset(double incrementDegrees) {
        hoodOffset += incrementDegrees;
        SmartDashboard.putNumber("LaunchCalculator/HoodOffset", hoodOffset);
    }

    public Translation2d getPassingTarget() {
        double flippedY = AllianceFlipUtil.apply(
                RobotState.getInstance().getEstimatedPose()).getY();
        boolean mirror = flippedY > FieldConstants.LinesHorizontal.center;
        return AllianceFlipUtil.apply(mirror ? kRightPassPosition : kLeftPassPosition);

        // if (FieldConstants.fieldWidth - hubPassLine > flippedY && flippedY > hubPassLine) {
        //     double interpolateZoneAmount =
        //             ((mirror ? FieldConstants.fieldWidth - flippedY : flippedY) - hubPassLine)
        //                     / (FieldConstants.LinesHorizontal.center - hubPassLine);
        //     double unflippedPoseY = mirror
        //             ? FieldConstants.fieldWidth - MathUtil.interpolate(
        //             yPassTarget, passingMinDistance, interpolateZoneAmount)
        //             : MathUtil.interpolate(yPassTarget, passingMinDistance, interpolateZoneAmount);
        //     return AllianceFlipUtil.apply(new Translation2d(xPassTarget, unflippedPoseY));
        // }

        // return AllianceFlipUtil.apply(new Translation2d(
        //         xPassTarget,
        //         mirror ? FieldConstants.fieldWidth - yPassTarget : yPassTarget));
    }
}