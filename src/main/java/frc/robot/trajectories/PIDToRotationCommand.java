package frc.robot.trajectories;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.util.DelayedBoolean;
import frc.lib.util.SynchronousPIDF;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;

public class PIDToRotationCommand extends Command {
	Rotation2d targetRotation;
	Angle epsilonAngle;
	DelayedBoolean atTarget;
	SynchronousPIDF headingController;

	public PIDToRotationCommand(
			Rotation2d targetRotation,
			Angle epsilonAngle,
			Time delayTime,
			SynchronousPIDF headingController) {
		addRequirements(Drive.mInstance);

		this.targetRotation = targetRotation;
		this.epsilonAngle = epsilonAngle;
		this.headingController = headingController;

		atTarget = new DelayedBoolean(Timer.getFPGATimestamp(), delayTime.in(Units.Seconds));
	}

	public PIDToRotationCommand(Rotation2d targetRotation, Angle epsilonAngle, Time delayTime) {
		this(targetRotation, epsilonAngle, delayTime, DriveConstants.mAutoAlignHeadingController);
	}

	public PIDToRotationCommand(Rotation2d targetRotation, Angle epsilonAngle) {
		this(targetRotation, epsilonAngle, Units.Seconds.of(0.0));
	}

	public PIDToRotationCommand(Rotation2d targetRotation) {
		this(targetRotation, Units.Degrees.of(10));
	}

	@Override
	public void execute() {
		headingController.setSetpoint(
				Units.Radians.of(MathUtil.angleModulus(targetRotation.getRadians())).in(Units.Rotations));

		Drive.mInstance.setSwerveRequest(
				DriveConstants.PIDToPoseRequest
						.withVelocityX(0.0)
						.withVelocityY(0.0)
						.withRotationalRate(Units.RotationsPerSecond.of(
								headingController.calculate(Units.Radians.of(MathUtil.angleModulus(
										Drive.mInstance.getPose().getRotation().getRadians()))
										.in(Units.Rotations)))));
	}

	@Override
	public boolean isFinished() {
		return atRotation();
	}

	public boolean atRotation() {
		Rotation2d currentRotation = Drive.mInstance.getPose().getRotation();
		boolean complete = atTarget.update(
				Timer.getFPGATimestamp(),
				MathUtil.angleModulus(Math.abs(currentRotation.minus(targetRotation).getRadians()))
						< epsilonAngle.in(Units.Radians));

		return complete;
	}
}