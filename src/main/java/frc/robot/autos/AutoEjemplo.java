package frc.robot.autos;

import com.ctre.phoenix6.swerve.SwerveRequest;

import choreo.auto.AutoFactory;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.lib.util.FieldLayout;
import frc.robot.RobotConstants;
import frc.robot.autos.Utils.AutoHelpers;
import frc.robot.autos.Utils.AutoModeBase;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;

public final class AutoEjemplo extends AutoModeBase {

    public AutoEjemplo(AutoFactory factory) {
        super(factory, "AutoEjemplo");

        AutoTrajectory path = trajectory("EventEjemplo");
		Pose2d startPose = FieldLayout.handleAllianceFlip(path.getInitialPose().get(), RobotConstants.isRedAlliance);
		path.atTime("Shoot").onTrue(IntakeDeploy.mInstance.deployCommand());

        prepRoutine(
			
			AutoHelpers.resetPoseIfWithoutEstimate(startPose),
			new InstantCommand(()->{Drive.mInstance.setSwerveRequest(new SwerveRequest.FieldCentric());}),
			cmdWithAccuracy(path)
			);
    }
}