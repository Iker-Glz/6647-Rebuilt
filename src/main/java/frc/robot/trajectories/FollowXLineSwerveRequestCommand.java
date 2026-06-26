package frc.robot.trajectories;

import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;

public class FollowXLineSwerveRequestCommand extends Command {
	private final double targetX;
	private final double velocityY;
	private final Rotation2d targetRotation;

	public FollowXLineSwerveRequestCommand(double targetX, double velocityY, Rotation2d targetRotation) {
		this.targetX = targetX;
		this.velocityY = velocityY;
		this.targetRotation = targetRotation;
		addRequirements(Drive.mInstance);
	}

	@Override
	public void initialize() {
        DriveConstants.mStayOnLineTranslationController.reset();
        DriveConstants.mStayOnLineHeadingController.reset();
	}

	@Override
	public void execute() {
		Pose2d currentPose = Drive.mInstance.getPose();

		// Keep Y using PID (Match FollowXLine logic: -calculate(target - current))
		double xSpeed = -DriveConstants.mStayOnLineTranslationController.calculate(targetX - currentPose.getX());

		// Keep Heading using PID
		double rotRate = DriveConstants.mStayOnLineHeadingController.calculate(
				currentPose.getRotation().minus(targetRotation).getRotations());

		Drive.mInstance.setSwerveRequest(DriveConstants.PIDToPoseRequest
				.withVelocityY(velocityY)
				.withVelocityX(xSpeed)
				.withRotationalRate(Units.RotationsPerSecond.of(rotRate)));
	}

	@Override
	public void end(boolean interrupted) {
		Drive.mInstance.setSwerveRequest(new SwerveRequest.FieldCentric());
        SmartDashboard.putBoolean("AutoPassCommand", false);
	}
}