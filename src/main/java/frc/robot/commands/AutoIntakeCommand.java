package frc.robot.commands;

import java.util.Set;

import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

import frc.robot.trajectories.FollowYLineSwerveRequestCommand;
import frc.robot.trajectories.FollowXLineSwerveRequestCommand;
import frc.robot.trajectories.PIDToPoseCommand;
import frc.robot.trajectories.PIDToRotationCommand;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj2.command.Command;  
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.lib.util.LimelightHelpers.PoseEstimate;
import frc.robot.Robot;
import frc.robot.autos.Utils.AutoHelpers;
import frc.robot.subsystems.drive.Drive;

public class AutoIntakeCommand {

    // margin errors
    private static final Distance MARGIN_ERROR_DIS = Units.Centimeters.of(50.0);
    private static final Angle MARGIN_ERROR_ANG = Units.Degrees.of(25);

    private static final Translation2d[] PASS_INTAKE = {
        new Translation2d(5.7, 1.8),//primera
        new Translation2d(5.7, 6.2),
        new Translation2d(5.7, 3.5),// segunda pos
        new Translation2d(5.7, 4.5),
        new Translation2d(7.3, 3.5),// tercera pos
        new Translation2d(7.3, 4.5),
        new Translation2d(10.7, 1.8),//primera de intake otro hub
        new Translation2d(10.7, 6.2),
        new Translation2d(10.7, 4.2),// segunda pos
        new Translation2d(10.7, 3.8)
	};

	private static Translation2d[] SHOOT_INTAKE = {
        new Translation2d(2.3, 0.5),//primera pos 
        new Translation2d(2.3, 7.5),
        new Translation2d(0.7, 0.5),// segunda pos
        new Translation2d(0.7, 7.5),
        new Translation2d(0.7, 2.5),// tercera pos
        new Translation2d(0.7, 5.5),
        new Translation2d(),
        new Translation2d()
	};

    private static Translation2d[] PASS_INTAKE_FLIP = {
        AllianceFlipUtil.forceApply(PASS_INTAKE[0]),
		AllianceFlipUtil.forceApply(PASS_INTAKE[1]),
        AllianceFlipUtil.forceApply(PASS_INTAKE[2]),
		AllianceFlipUtil.forceApply(PASS_INTAKE[3]),
        AllianceFlipUtil.forceApply(PASS_INTAKE[4]),
		AllianceFlipUtil.forceApply(PASS_INTAKE[5]),
        AllianceFlipUtil.forceApply(PASS_INTAKE[6]),
		AllianceFlipUtil.forceApply(PASS_INTAKE[7]),
        AllianceFlipUtil.forceApply(PASS_INTAKE[8]),
		AllianceFlipUtil.forceApply(PASS_INTAKE[9])
    };
    private static Translation2d[] SHOOT_INTAKE_FLIP = {
        AllianceFlipUtil.forceApply(SHOOT_INTAKE[0]),
		AllianceFlipUtil.forceApply(SHOOT_INTAKE[1]),
        AllianceFlipUtil.forceApply(SHOOT_INTAKE[2]),
		AllianceFlipUtil.forceApply(SHOOT_INTAKE[3]),
        AllianceFlipUtil.forceApply(SHOOT_INTAKE[4]),
		AllianceFlipUtil.forceApply(SHOOT_INTAKE[5]),
        new Translation2d(),
        new Translation2d()
    };


	public static Command autoIntake(boolean forceAllianceFlip) {
    return new DeferredCommand(
        () -> {
            Pose2d pose = Drive.mInstance.getPose();

            // que intake usar usar
            Translation2d[] intakeToUse = forceAllianceFlip?
                new Translation2d[]{
                    PASS_INTAKE_FLIP[0],
                    SHOOT_INTAKE_FLIP[0],
                    PASS_INTAKE_FLIP[1],
                    SHOOT_INTAKE_FLIP[1],
                    PASS_INTAKE_FLIP[6],
                    PASS_INTAKE_FLIP[7]
                }:new Translation2d[]{
                    PASS_INTAKE[0],
                    SHOOT_INTAKE[0],
                    PASS_INTAKE[1],
                    SHOOT_INTAKE[1],
                    PASS_INTAKE[6],
                    PASS_INTAKE[7]
                };
                
            // elejir path mas cercano
            Translation2d closestCenter = intakeToUse[0];
            double minDistance = pose.getTranslation().getDistance(closestCenter);
            for (int i = 1; i < intakeToUse.length; i++) {
                double distance = pose.getTranslation().getDistance(intakeToUse[i]);
                if (distance < minDistance) {
                    minDistance = distance;
                    closestCenter = intakeToUse[i];
                }
            }


            double targetY = closestCenter.getY();
            double targetX = closestCenter.getX();

            Rotation2d secondTargetRotation = null;
            
            // esta shooteando o intakeando xd
            boolean shoot = false;
            Translation2d[] nextPos = null;

            // logica para elejir las siguientes posiciones hise ragequit de hacer una formula
            // asi que lo hice muy mal y claude resuelve lo de los heading lo puse yo
            record RouteGroup(Translation2d[] points, boolean shootSide, Rotation2d secondHeading) {}
            RouteGroup[] groups = {
                                                                    //      0           
                                                                    // 90       -90     driver view
                                                                    //      180
                new RouteGroup(SHOOT_INTAKE,      true,  Rotation2d.fromDegrees(90)),
                new RouteGroup(PASS_INTAKE,       false, Rotation2d.fromDegrees(0)),
                new RouteGroup(SHOOT_INTAKE_FLIP, true,  Rotation2d.fromDegrees(90)),
                new RouteGroup(PASS_INTAKE_FLIP,  false, Rotation2d.fromDegrees(0)),
            };

            for (RouteGroup group : groups) {
                for (int i = 0; i < 2; i++) {
                    if (closestCenter == group.points()[i]) {
                        //ir por cada uno para ver cual es
                        // y ponerle su respectivo heading y si es shoot o no
                        nextPos = new Translation2d[]{
                            group.points()[i + 2],
                            group.points()[i + 4]
                        };
                        
                        if (pose.getY()>4&&group.secondHeading().getDegrees()==90) {
                            //para que tenga el heading bien sin importar derecha o izquierda para shoot
                            secondTargetRotation=Rotation2d.fromDegrees(-90);
                        }
                        else{
                            secondTargetRotation = group.secondHeading();
                        }
                        shoot = group.shootSide();
                        break;
                    }
                }
                if (nextPos != null) break;// descubri que este seguia corriendo asi que le puse este otro break
            }
            if (nextPos == null){//por si es el pass de far
                for (RouteGroup group : groups){
                    for (int i = 6; i <= 7; i++){   
                        if (closestCenter == group.points()[i]){
                            nextPos = new Translation2d[]{
                                group.points()[i + 2]
                            };
                            secondTargetRotation = group.secondHeading();
                            shoot = group.shootSide();
                            break;
                        }
                    }
                    if (nextPos != null) break;
                }
            }
            // set rotation inicial
            Rotation2d targetRotation = shoot?
                Rotation2d.fromDegrees(180)
                :pose.getY()<4?Rotation2d.fromDegrees(90):
                Rotation2d.fromDegrees(-90);

            Pose2d approachPose = new Pose2d(targetX, targetY, targetRotation);
            Pose2d secondPose = new Pose2d(nextPos[0].getX(), nextPos[0].getY(), targetRotation);
            // Si preguntan porque le paso esos valores de 25cm y 25degrees es el margin error los movi al inicio
            // lo mismo que en autopasscommand , Units.Centimeters.of(25.0), Units.Degrees.of(15)
            if(closestCenter==PASS_INTAKE[6]||closestCenter==PASS_INTAKE[7]||closestCenter==PASS_INTAKE_FLIP[6]||closestCenter==PASS_INTAKE_FLIP[7]){
                 return new InstantCommand(()->SmartDashboard.putBoolean("AutoIntakeCommand", true))
                .andThen(new PIDToPoseCommand(approachPose, MARGIN_ERROR_DIS, MARGIN_ERROR_ANG))
                .andThen(new PIDToPoseCommand(secondPose, MARGIN_ERROR_DIS, MARGIN_ERROR_ANG))
                .finallyDo((interrupted) -> SmartDashboard.putBoolean("AutoIntakeCommand", false));
            }else{
                Pose2d thirdPose = new Pose2d(nextPos[1].getX(), nextPos[1].getY(), secondTargetRotation);
                return new InstantCommand(()->SmartDashboard.putBoolean("AutoIntakeCommand", true))
                .andThen(new PIDToPoseCommand(approachPose, MARGIN_ERROR_DIS, MARGIN_ERROR_ANG))
                // .andThen(new IntakeCommand(IntakeCommand.Action.FUELING))//no sirve fuck
                .andThen(new PIDToPoseCommand(secondPose, MARGIN_ERROR_DIS, MARGIN_ERROR_ANG))
                .andThen(new PIDToRotationCommand(secondTargetRotation, MARGIN_ERROR_ANG))
                .andThen(new PIDToPoseCommand(thirdPose, MARGIN_ERROR_DIS, MARGIN_ERROR_ANG))
                .finallyDo((interrupted) -> SmartDashboard.putBoolean("AutoIntakeCommand", false));
            }
        },
        Set.of(Drive.mInstance));
}
    
}
