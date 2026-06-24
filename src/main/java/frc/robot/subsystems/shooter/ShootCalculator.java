// Copyright (c) 2025-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.shooter;

import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.shooter.ShooterConstants.CalculatorConstants;
import lombok.experimental.ExtensionMethod;
import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.Mock.RobotState;
import org.littletonrobotics.frc2026.launcher.LaunchCalculator;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;
import org.littletonrobotics.frc2026.util.geometry.GeomUtil;

@ExtensionMethod({GeomUtil.class})
public class ShootCalculator {
  private static ShootCalculator instance;

  private final LinearFilter turretAngleFilter =
      LinearFilter.movingAverage((int) (0.1 / CalculatorConstants.loopPeriodSecs));
  private final LinearFilter hoodAngleFilter =
      LinearFilter.movingAverage((int) (0.1 / CalculatorConstants.loopPeriodSecs));

  private Rotation2d lastTurretAngle;
  private double lastHoodAngle;
  private Rotation2d turretAngle;
  private double hoodAngle = Double.NaN;
  private double turretVelocity;
  private double hoodVelocity;

  StructPublisher<Pose2d> lookaheadPosePublisher = NetworkTableInstance.getDefault()
			.getStructTopic("shootCalculator/LookaheadPose", Pose2d.struct)
			.publish();

  public static ShootCalculator getInstance() {
    if (instance == null) instance = new ShootCalculator();
    return instance;
  }

  public record ShootingParameters(
      boolean isValid,
      Rotation2d turretAngle,
      double turretVelocity,
      double hoodAngle,
      double hoodVelocity,
      double flywheelSpeed,
      Translation2d target) {}

  // Cache parameters
  private ShootingParameters latestParameters = null;

  private static double minDistance;
  private static double maxDistance;
  private static double phaseDelay;
  private static final InterpolatingTreeMap<Double, Rotation2d> shootHoodAngleMap =
      new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), Rotation2d::interpolate);
  private static final InterpolatingDoubleTreeMap shootFlywheelSpeedMap =
      new InterpolatingDoubleTreeMap();
  private static final InterpolatingDoubleTreeMap timeOfFlightMap =
      new InterpolatingDoubleTreeMap();

  static {
    minDistance = 0.9;
    maxDistance = 4.9;

    phaseDelay = 0.03;

    shootHoodAngleMap.put(0.96, Rotation2d.fromDegrees(10.0));
    shootHoodAngleMap.put(1.16, Rotation2d.fromDegrees(12.0));
    shootHoodAngleMap.put(1.58, Rotation2d.fromDegrees(14.0));
    shootHoodAngleMap.put(2.07, Rotation2d.fromDegrees(18.5));
    shootHoodAngleMap.put(2.37, Rotation2d.fromDegrees(22.0));
    shootHoodAngleMap.put(2.47, Rotation2d.fromDegrees(23.0));
    shootHoodAngleMap.put(2.70, Rotation2d.fromDegrees(24.0));
    shootHoodAngleMap.put(2.94, Rotation2d.fromDegrees(25.0));
    shootHoodAngleMap.put(3.48, Rotation2d.fromDegrees(27.0));
    shootHoodAngleMap.put(3.92, Rotation2d.fromDegrees(32.0));
    shootHoodAngleMap.put(4.35, Rotation2d.fromDegrees(34.0));
    shootHoodAngleMap.put(4.84, Rotation2d.fromDegrees(38.0));

    shootFlywheelSpeedMap.put(0.96, 150.0);
    shootFlywheelSpeedMap.put(1.16, 155.0);
    shootFlywheelSpeedMap.put(1.58, 160.0);
    shootFlywheelSpeedMap.put(2.07, 165.0);
    shootFlywheelSpeedMap.put(2.37, 170.0);
    shootFlywheelSpeedMap.put(2.47, 170.0);
    shootFlywheelSpeedMap.put(2.70, 170.0);
    shootFlywheelSpeedMap.put(2.94, 175.0);
    shootFlywheelSpeedMap.put(3.48, 175.0);
    shootFlywheelSpeedMap.put(3.92, 180.0);
    shootFlywheelSpeedMap.put(4.35, 185.0);
    shootFlywheelSpeedMap.put(4.84, 190.0);

    timeOfFlightMap.put(5.68, 1.16);
    timeOfFlightMap.put(4.55, 1.12);
    timeOfFlightMap.put(3.15, 1.11);
    timeOfFlightMap.put(1.88, 1.09);
    timeOfFlightMap.put(1.38, 0.90);
  }

  public ShootingParameters getParameters() {
    // if (latestParameters != null) {
    //   return latestParameters;
    // }

    // Calculate estimated pose while accounting for phase delay
    Pose2d estimatedPose = RobotState.getInstance().getEstimatedPose();
    ChassisSpeeds robotRelativeVelocity = RobotState.getInstance().getRobotVelocity();
    estimatedPose =
        estimatedPose.exp(
            new Twist2d(
                robotRelativeVelocity.vxMetersPerSecond * phaseDelay,
                robotRelativeVelocity.vyMetersPerSecond * phaseDelay,
                robotRelativeVelocity.omegaRadiansPerSecond * phaseDelay));

    // Calculate distance from turret to target
    Translation2d target = LaunchCalculator.getInstance().getParameters().target();
    Pose2d turretPosition = estimatedPose.transformBy(ShooterConstants.robotToTurret.toTransform2d());
    double turretToTargetDistance = target.getDistance(turretPosition.getTranslation());

    // Calculate field relative turret velocity
    ChassisSpeeds robotVelocity = RobotState.getInstance().getFieldVelocity();
    double robotAngle = estimatedPose.getRotation().getRadians();
    double turretVelocityX =
        robotVelocity.vxMetersPerSecond
            + robotVelocity.omegaRadiansPerSecond
                * (ShooterConstants.robotToTurret.getY() * Math.cos(robotAngle)
                    - ShooterConstants.robotToTurret.getX() * Math.sin(robotAngle));
    double turretVelocityY =
        robotVelocity.vyMetersPerSecond
            + robotVelocity.omegaRadiansPerSecond
                * (ShooterConstants.robotToTurret.getX() * Math.cos(robotAngle)
                    - ShooterConstants.robotToTurret.getY() * Math.sin(robotAngle));

    // el for es para mas acurracy en shoot on the move xd
    double timeOfFlight;
    Pose2d lookaheadPose = turretPosition;
    double lookaheadTurretToTargetDistance = turretToTargetDistance;
    for (int i = 0; i < 20; i++) {
      timeOfFlight = timeOfFlightMap.get(lookaheadTurretToTargetDistance);
      double offsetX = turretVelocityX * timeOfFlight;
      double offsetY = turretVelocityY * timeOfFlight;
      lookaheadPose =
          new Pose2d(
              turretPosition.getTranslation().plus(new Translation2d(offsetX, offsetY)),
              turretPosition.getRotation());
      lookaheadTurretToTargetDistance = target.getDistance(lookaheadPose.getTranslation());
    }

    // Calculate parameters accounted for imparted velocity
    turretAngle = target.minus(lookaheadPose.getTranslation()).getAngle();
    hoodAngle = shootHoodAngleMap.get(lookaheadTurretToTargetDistance).getRadians();
    if (lastTurretAngle == null) lastTurretAngle = turretAngle;
    if (Double.isNaN(lastHoodAngle)) lastHoodAngle = hoodAngle;
    turretVelocity =
        turretAngleFilter.calculate(
            turretAngle.minus(lastTurretAngle).getRadians() / ShooterConstants.CalculatorConstants.loopPeriodSecs);
    hoodVelocity =
        hoodAngleFilter.calculate((hoodAngle - lastHoodAngle) / ShooterConstants.CalculatorConstants.loopPeriodSecs);
    lastTurretAngle = turretAngle;
    lastHoodAngle = hoodAngle;
    latestParameters =
        new ShootingParameters(
            lookaheadTurretToTargetDistance >= minDistance
                && lookaheadTurretToTargetDistance <= maxDistance,
            turretAngle,
            turretVelocity,
            hoodAngle,
            hoodVelocity,
            shootFlywheelSpeedMap.get(lookaheadTurretToTargetDistance)*3.0,
            target);

    // Log calculated values
    lookaheadPosePublisher.set(lookaheadPose);
    SmartDashboard.putNumber("shootCalculator/TurretToTargetDistance", lookaheadTurretToTargetDistance);

    return latestParameters;
  }

  public void clearShootingParameters() {
    latestParameters = null;
  }
}