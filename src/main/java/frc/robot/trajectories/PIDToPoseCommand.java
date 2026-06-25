package frc.robot.trajectories;

import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.lib.logging.LogUtil;
import frc.lib.util.DelayedBoolean;
import frc.lib.util.FieldLayout.Level;
import frc.lib.util.SynchronousPIDF;
import frc.lib.util.Util;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;

public class PIDToPoseCommand extends Command {
	Pose2d finalPose;
	Distance epsilonDist;
	Angle epsilonAngle;
	Util.Pose2dTimeInterpolable interpolable;
	DelayedBoolean atTarget;
	boolean isAuto;
	SynchronousPIDF translationController;
	SynchronousPIDF headingController;

    public static final Angle kBumpAngleEpsilon = Units.Degrees.of(4.2);
	public static final Distance kBumpDistanceEpsilon = Units.Centimeters.of(8.0);
	public static final Time kScoringDelay = Units.Seconds.of(0.0);
    private double delayTimeSeconds;

	public PIDToPoseCommand(Pose2d finalPose, Distance epsilonDist, Angle epsilonAngle,
        Time delayTime, SynchronousPIDF translationController, SynchronousPIDF headingController) {
        addRequirements(Drive.mInstance, Drive.mInstance.getGeneratedDrive());
        this.finalPose = finalPose;
        this.epsilonDist = epsilonDist;
        this.epsilonAngle = epsilonAngle;
        this.translationController = translationController;
        this.headingController = headingController;
        this.delayTimeSeconds = delayTime.in(Units.Seconds);

        atTarget = new DelayedBoolean(Timer.getFPGATimestamp(), delayTimeSeconds);
    }

	public PIDToPoseCommand(
			Pose2d finalPose,
			Distance epsilonDist,
			Angle epsilonAngle,
			Time delayTime,
			Time lookaheadTime,
			Rotation2d targetRotation) {
		this(
				finalPose,
				epsilonDist,
				epsilonAngle,
				delayTime,
				DriveConstants.mAutoAlignTranslationController,
				DriveConstants.mAutoAlignHeadingController);
	}

	public PIDToPoseCommand(
			Pose2d finalPose,
			Distance epsilonDist,
			Angle epsilonAngle,
			Time delayTime,
			Time lookaheadTime,
			SynchronousPIDF translationController,
			SynchronousPIDF headingController) {
		this(
				finalPose,
				epsilonDist,
				epsilonAngle,
				delayTime,
				translationController,
				headingController);
	}

	public PIDToPoseCommand(
			Pose2d finalPose,
			Time delayTime,
			SynchronousPIDF translationController,
			SynchronousPIDF headingController) {
		this(
				finalPose,
				Units.Centimeters.of(4.0),
				Units.Degrees.of(0.8),
				delayTime,
				translationController,
				headingController);
	}

	public PIDToPoseCommand(
			Pose2d finalPose,
			Time delayTime,
			Time lookaheadTime,
			SynchronousPIDF translationController,
			SynchronousPIDF headingController) {
		this(finalPose, delayTime, translationController, headingController);
	}

	public PIDToPoseCommand(Pose2d rawEndPose, Level level, boolean diffParams) {
		this(
				rawEndPose.transformBy(new Transform2d(new Translation2d(), Rotation2d.k180deg)),
				kBumpDistanceEpsilon,
				kBumpAngleEpsilon,
				kScoringDelay,
				DriveConstants.mAutoAlignTranslationController,
				DriveConstants.mAutoAlignHeadingController);
	}

	public PIDToPoseCommand(
			Pose2d finalPose,
			Distance epsilonDist,
			Angle epsilonAngle,
			SynchronousPIDF translationController,
			SynchronousPIDF headingController) {
		this(
				finalPose,
				epsilonDist,
				epsilonAngle,
				Units.Seconds.of(0.0),
				translationController,
				headingController);
	}

	public PIDToPoseCommand(
			Pose2d finalPose, SynchronousPIDF translationController, SynchronousPIDF headingController) {
		this(finalPose, Units.Seconds.of(0.00), Units.Seconds.of(0.16), translationController, headingController);
	}

	public PIDToPoseCommand(Pose2d finalPose) {
		this(finalPose, DriveConstants.mAutoAlignTranslationController, DriveConstants.mAutoAlignHeadingController);
	}

	public PIDToPoseCommand(Pose2d finalPose, Distance epsilonDist) {
        this(
                finalPose,
                epsilonDist,
                Units.Degrees.of(0.8), // Default angle tolerance
                Units.Seconds.of(0.0), // Default delay
                DriveConstants.mAutoAlignTranslationController,
                DriveConstants.mAutoAlignHeadingController);
    }

	public PIDToPoseCommand(Pose2d finalPose, Distance epsilonDist, Angle epsilonAngle) {
        this(
                finalPose,
                epsilonDist,
				epsilonAngle,
                Units.Seconds.of(0.0), // Default delay
                DriveConstants.mAutoAlignTranslationController,
                DriveConstants.mAutoAlignHeadingController);
    }

	/* AUTO ALIGN PID TO POSE COMMANDS */


	@Override
	public void initialize() {
        SmartDashboard.putBoolean("AutoPassCommand", true);
        System.out.println("PIDToPoseCommand Init target: " + finalPose);
        atTarget = new DelayedBoolean(Timer.getFPGATimestamp(), delayTimeSeconds);
	}

	@Override
	public void execute() {
        Pose2d current = Drive.mInstance.getPose();
        double dx = finalPose.getX() - current.getX();
        double dy = finalPose.getY() - current.getY();
        System.out.println("PID input dx: " + dx + " dy: " + dy);
        
        var request = DriveConstants.getPIDToPoseRequestUpdater(finalPose, translationController, headingController)
                .apply(DriveConstants.PIDToPoseRequest);
        System.out.println("Request type: " + request.getClass().getSimpleName());
        
        Drive.mInstance.setSwerveRequest(request);
	}

	@Override
	public void end(boolean interrupted) {
        System.out.println("PIDToPoseCommand end interrupted: " + interrupted);
        SmartDashboard.putBoolean("AutoPassCommand", false);
		Drive.mInstance.setSwerveRequest(new SwerveRequest.ApplyRobotSpeeds());
	}

	@Override
	public boolean isFinished() {
        boolean done = atEndPose();
        System.out.println("PIDToPoseCommand isFinished: " + done);
		return done;
	}

	public boolean atEndPose() {
		Pose2d currentPose = Drive.mInstance.getPose();
		// SmartDashboard.putNumber(
		// 		"Auto Align PID/AngleModulus",
		// 		MathUtil.angleModulus(Math.abs(
		// 				currentPose.getRotation().minus(finalPose.getRotation()).getRadians())));

		boolean complete = atTarget.update(
				Timer.getFPGATimestamp(),
				currentPose.getTranslation().getDistance(finalPose.getTranslation()) < epsilonDist.in(Units.Meters)
						&& MathUtil.angleModulus(Math.abs(currentPose
										.getRotation()
										.minus(finalPose.getRotation())
										.getRadians()))
								< epsilonAngle.in(Units.Radians));

		SmartDashboard.putBoolean("Auto Align PID/Completed", complete);
		SmartDashboard.putBoolean(
				"Auto Align PID/Translation Completed",
				currentPose.getTranslation().getDistance(finalPose.getTranslation()) < epsilonDist.in(Units.Meters));
		SmartDashboard.putBoolean(
				"Auto Align PID/Rotation Completed",
				MathUtil.angleModulus(Math.abs(currentPose
								.getRotation()
								.minus(finalPose.getRotation())
								.getRadians()))
						< epsilonAngle.in(Units.Radians));
		SmartDashboard.putNumber(
				"Auto Align PID/Distance Away Inches",
				currentPose.getTranslation().getDistance(finalPose.getTranslation()) * 39.37);

		return complete;
	}

	public Distance distanceFromEnd() {
		return Units.Meters.of(Drive.mInstance
				.getPose()
				.getTranslation()
				.minus(finalPose.getTranslation())
				.getNorm());
	}
}