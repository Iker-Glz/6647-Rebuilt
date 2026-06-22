package org.littletonrobotics.frc2026.launcher;

import lombok.Getter;
import lombok.experimental.ExtensionMethod;

import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.Mock.LoggedTunableNumber;
import org.littletonrobotics.frc2026.Mock.Logger;
import org.littletonrobotics.frc2026.Mock.RobotState;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;
import org.littletonrobotics.frc2026.util.geometry.GeomUtil;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

@ExtensionMethod({GeomUtil.class})
public class LaunchCalculator {
    private static LaunchCalculator instance;

    @Getter private double hoodOffset = 0.0;
    @Getter private double flywheelSpeedMultiplier = 1.0;

    public static LaunchCalculator getInstance() {
        if (instance == null) {
            instance = new LaunchCalculator();
        }
        return instance;
    }

    private static final Translation2d kGoalPosition = new Translation2d(4.623220920562744,4.031761169433594);

    private static final InterpolatingTreeMap<Double, Rotation2d> hoodAngleMap =
      new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), Rotation2d::interpolate);
    private static final InterpolatingDoubleTreeMap flywheelSpeedMap =
      new InterpolatingDoubleTreeMap();
    /* private static final InterpolatingDoubleTreeMap timeOfFlightMap = despues para shoot on the move si es que nos da tiempo
      new InterpolatingDoubleTreeMap();*/

    static {
        //(meters, degrees) unidades para que no se pierdan alex's
        // hoodAngleMap.put(1.58, Rotation2d.fromDegrees(20.0));

        //(meters, rads/s) unidades para que no se pierdan alex's
        // flywheelSpeedMap.put(1.58, 160.0);
    }

    private LaunchCalculator() {
        edu.wpi.first.networktables.NetworkTableInstance.getDefault()
                .getTable("SmartDashboard")
                .getEntry("LaunchCalculator/HoodOffset")
                .setDouble(4.5);
        edu.wpi.first.networktables.NetworkTableInstance.getDefault()
                .getTable("SmartDashboard")
                .getEntry("LaunchCalculator/flywheelSpeedMultiplier")
                .setDouble(100.0);
    }
    double hoodTuneableValue=4.5;
    double flywheelTuneableValue=100;

    public void addHoodTuner(){
        hoodTuneableValue=hoodTuneableValue+0.5;
    }
    public void substractHoodTuner(){
        hoodTuneableValue=hoodTuneableValue-0.5;
    }
    public void addFlywheelTuner(){
        flywheelTuneableValue=flywheelTuneableValue+50;
    }
    public void substractFlywheelTuner(){
        flywheelTuneableValue=flywheelTuneableValue-50;
    }

    public LaunchParameters calculate() {
        // Esto es el @Config
        hoodTuneableValue = SmartDashboard.getNumber("LaunchCalculator/hoodOffset", hoodTuneableValue);
        flywheelTuneableValue = SmartDashboard.getNumber("LaunchCalculator/flywheelSpeedMultiplier", flywheelSpeedMultiplier);

        Pose2d robotPose = RobotState.getInstance().getEstimatedPose();
        Translation2d goal = AllianceFlipUtil.apply(kGoalPosition);

        double distance = Math.hypot(
                robotPose.getX() - goal.getX(),
                robotPose.getY() - goal.getY());

        // double hoodDeg = hoodAngleMap.get(distance).getDegrees();
        double tunedHoodDeg = hoodTuneableValue;
        // double tunedHoodDeg = hoodDeg + hoodOffset;

        // double flywheelRadS = flywheelSpeedMap.get(distance);
        double tunedFlywheelRadS = flywheelTuneableValue;

        Logger.recordOutput("LaunchCalculator/DistanceToGoal", distance);
        Logger.recordOutput("LaunchCalculator/HoodAngleDeg", tunedHoodDeg);
        Logger.recordOutput("LaunchCalculator/hoodOffset", hoodOffset);
        Logger.recordOutput("LaunchCalculator/FlywheelRadS", tunedFlywheelRadS);
        Logger.recordOutput("LaunchCalculator/FlywheelMultiplier", flywheelSpeedMultiplier);

        SmartDashboard.putNumber("LaunchCalculator/DistanceToGoal", distance);

        return new LaunchParameters(
                tunedHoodDeg,
                tunedFlywheelRadS,
                distance);
    }

    public record LaunchParameters(
            double hoodAngleDeg,
            double flywheelSpeedRadS,
            double distanceMeters) {
    }

    public void incrementHoodAngleOffset(double incrementDegrees) {
        hoodOffset += incrementDegrees;
        SmartDashboard.putNumber("LaunchCalculator/hoodOffset", hoodOffset);
    }
    
}