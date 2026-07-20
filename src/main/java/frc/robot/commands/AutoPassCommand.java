package frc.robot.commands;

import java.util.Set;

import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

import frc.robot.trajectories.FollowYLineSwerveRequestCommand;
import frc.robot.trajectories.FollowXLineSwerveRequestCommand;
import frc.robot.trajectories.PIDToPoseCommand;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj2.command.Command;  
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Robot;
import frc.robot.autos.Utils.AutoHelpers;
import frc.robot.subsystems.drive.Drive;

public class AutoPassCommand {

    private static final Translation2d[] TRENCH_CENTERS = {
            FieldConstants.RightTrench,
            FieldConstants.LeftTrench,
            AllianceFlipUtil.forceApply(FieldConstants.LeftTrench),
            AllianceFlipUtil.forceApply(FieldConstants.RightTrench)
    };

    private static Translation2d[] BUMP_CENTERS = {
            new Translation2d(FieldConstants.RightTrench.getX(), 5.536086559295654),
            new Translation2d(FieldConstants.LeftTrench.getX(), 2.513244390487671),
            new Translation2d(),
            new Translation2d()

    };
    static {
        BUMP_CENTERS[2] = AllianceFlipUtil.forceApply(BUMP_CENTERS[0]);
        BUMP_CENTERS[3] = AllianceFlipUtil.forceApply(BUMP_CENTERS[1]);
    }

    public static Command autoPass(boolean forceAllianceFlip, boolean bump){
        return autoPass(forceAllianceFlip, bump, 1);
    }

    public static Command autoPass(boolean forceAllianceFlip, boolean bump, double time) {
    return new DeferredCommand(
        () -> {
            Pose2d pose = Drive.mInstance.getPose();

            // boolean targetBumpTrench = bump;//para ver que si sirva en simulador
            boolean targetBump = Robot.isReal()&&bump;

            // que bumpers usar
            Translation2d[] centersToUse = targetBump?// true usar bump else trench
                forceAllianceFlip?//el force allianceflip usar o no usar
                    new Translation2d[]{
                        BUMP_CENTERS[2],
                        BUMP_CENTERS[3]
                    }:
                    new Translation2d[]{
                        BUMP_CENTERS[0],
                        BUMP_CENTERS[1]
                    }:
                forceAllianceFlip?//lo mismo de force alliance flip
                    new Translation2d[]{
                        TRENCH_CENTERS[2],
                        TRENCH_CENTERS[3]
                    }:
                    new Translation2d[]{
                        TRENCH_CENTERS[0],
                        TRENCH_CENTERS[1]
                    };


            // elejir bump o trench mas cercano
            Translation2d closestCenter = centersToUse[0];
            double minDistance = pose.getTranslation().getDistance(closestCenter);
            for (int i = 1; i < centersToUse.length; i++) {
                double distance = pose.getTranslation().getDistance(centersToUse[i]);
                if (distance < minDistance) {
                    minDistance = distance;
                    closestCenter = centersToUse[i];
                }
            }

            double targetY = closestCenter.getY();
            double x_c = closestCenter.getX();
            double gateStartX = x_c - 1.2;
            double gateEndX = x_c + 1.2;

            double distToStart = Math.abs(pose.getX() - gateStartX);
            double distToEnd = Math.abs(pose.getX() - gateEndX);
            boolean reversed = distToEnd < distToStart;


            double targetX = reversed ? gateEndX : gateStartX;
            double velocityX = reversed ? -7.0 : 7.0;
            
            // el robot no cabe en trench a 45grados asi que lo pongo en 0 90 -90 y 180 
            Rotation2d targetRotation = targetBump?
                AutoHelpers.snapRotation45(pose.getRotation()):
                    AutoHelpers.snapRotationTrench(pose.getRotation());

            Command traversal = new FollowYLineSwerveRequestCommand(targetY, velocityX, targetRotation)
                .withTimeout(time);

            if (pose.getX() > gateStartX && pose.getX() < gateEndX) {
                return traversal;
            }

            Pose2d approachPose = new Pose2d(targetX, targetY, targetRotation);
            // Si preguntan porque le paso esos valores de 25cm y 25degrees es el margin error
            // ya no es necesario pero estan comentados por si falla cuando lo pruebe en la vida real y si falle
            return new InstantCommand(()->SmartDashboard.putBoolean("AutoPassCommand", true))
                .andThen(new PIDToPoseCommand(approachPose, Units.Centimeters.of(25.0), Units.Degrees.of(15)))
                .andThen(traversal)
                .finallyDo((interrupted) -> SmartDashboard.putBoolean("AutoPassCommand", false));
        },
        Set.of(Drive.mInstance));
}
    
}
