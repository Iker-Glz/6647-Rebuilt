package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.lib.logging.LogUtil;
import frc.lib.util.FieldLayout.Level;
import frc.lib.util.SynchronousPIDF;
import frc.lib.util.Util;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.Shift;
import frc.robot.controlboard.ControlBoardConstants;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.shooter.Shooter;
import org.littletonrobotics.frc2026.util.geometry.GeomUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import lombok.Getter;
import lombok.Setter;

import static edu.wpi.first.units.Units.Degrees;

import java.util.function.Supplier;
import java.util.function.UnaryOperator;

import org.littletonrobotics.frc2026.Mock.Logger;

public class DriveConstants {
	public static final LinearVelocity kMaxSpeed = Robot.isReal() ? TunerConstants.kSpeedAt12Volts.times(1)
			: TunerConstants.kSpeedAt12Volts;
	public static final LinearVelocity kMaxSpeedFAST = kMaxSpeed.times(2.0);
	public static final LinearVelocity kMaxSpeedSLOW = Robot.isReal() ? kMaxSpeed.times(0.15) : kMaxSpeed.times(0.25);

	public static final LinearAcceleration kMaxAcceleration = Units.MetersPerSecondPerSecond.of(12.0);
	public static final AngularVelocity kMaxAngularRate = Units.RadiansPerSecond.of(2.75 * Math.PI);
	public static final AngularVelocity kMaxAngularRateFAST = kMaxAngularRate.times(2.0);
	public static final AngularAcceleration kMaxAngularAcceleration = kMaxAngularRate.div(0.1).per(Units.Second);

	public static final LinearVelocity kMaxSpeedTippy = kMaxSpeed.div(2.0);
	public static final LinearVelocity kMaxSpeedVeryTippy = kMaxSpeed.div(2.9);

	public static final LinearVelocity kChoreoMaxSpeed = kMaxSpeed.times(0.85);
	public static final LinearAcceleration kChoreoMaxAcceleration = kMaxAcceleration.times(0.7);

	public static final LinearVelocity kDetectionMaxSpeed = kMaxSpeed.times(0.5);

	public static final LinearVelocity kScoringTranslationMaxSpeed = Units.Centimeters.of(15.0).per(Units.Seconds);
	public static final AngularVelocity kScoringRotationMaxSpeed = Units.Degrees.of(7.0).per(Units.Seconds);

	public static final double kCORMinErrorDeg = 15.0;
	public static final double kCORMaxErrorDeg = 30.0;

	public static void exitController(ProfiledPIDController controller) {
		controller.reset(controller.getGoal());
	}

	private static SynchronousPIDF getAutoAlignHeadingController() {
		SynchronousPIDF controller = new SynchronousPIDF(
				6.7, // Proportional
				0.0, // Integral
				0.1 // Derivative
		);
		controller.setInputRange(-0.5, 0.5);
		controller.setMaxAbsoluteOutput(kMaxAngularRate.in(Units.RotationsPerSecond));
		controller.setContinuous();
		return controller;
	}

	private static SynchronousPIDF getAutoAlignTranslationController() {
		SynchronousPIDF controller = new SynchronousPIDF(
				4.5, // Proportional
				0.0, // Integral
				0.0 // Derivative
		);
		controller.setMaxAbsoluteOutput(kMaxSpeed.in(Units.MetersPerSecond));
		return controller;
	}

	private static SynchronousPIDF getAutoAlignTippyHeadingController() {
		SynchronousPIDF controller = new SynchronousPIDF(
				5.0, // Proportional
				0.0, // Integral
				0.0 // Derivative
		);
		controller.setInputRange(-0.5, 0.5);
		controller.setMaxAbsoluteOutput(kMaxAngularRate.times(0.5).in(Units.RotationsPerSecond));
		controller.setContinuous();
		return controller;
	}

	private static SynchronousPIDF getAutoAlignTippyTranslationController() {
		SynchronousPIDF controller = new SynchronousPIDF(
				2.6, // Proportional
				0.0, // Integral
				0.0 // Derivative
		);
		controller.setMaxAbsoluteOutput(kMaxSpeedTippy.in(Units.MetersPerSecond));
		return controller;
	}

	private static SynchronousPIDF getAutoAlignVeryTippyHeadingController() {
		SynchronousPIDF controller = new SynchronousPIDF(
				5.2, // Proportional
				0.0, // Integral
				0.0 // Derivative
		);
		controller.setInputRange(-0.5, 0.5);
		controller.setMaxAbsoluteOutput(kMaxAngularRate.times(0.25).in(Units.RotationsPerSecond));
		controller.setContinuous();
		return controller;
	}

	private static SynchronousPIDF getAutoAlignVeryTippyTranslationController() {
		SynchronousPIDF controller = new SynchronousPIDF(
				2.8, // Proportional
				0.0, // Integral
				0.0 // Derivative
		);
		controller.setMaxAbsoluteOutput(kMaxSpeedVeryTippy.in(Units.MetersPerSecond));
		return controller;
	}

	private static SynchronousPIDF getChoreoHeadingController() {
		SynchronousPIDF controller = new SynchronousPIDF(
				6.7, // Proportional
				0.0, // Integral
				0.1 // Derivative
		);
		controller.setInputRange(0, 360);
		return controller;
	}

	private static SynchronousPIDF getChoreoTranslationController() {
		SynchronousPIDF controller = new SynchronousPIDF(
				3.0, // Proportional
				0.0, // Integral
				0.0 // Derivative
		);
		controller.setMaxAbsoluteOutput(kMaxSpeed.in(Units.MetersPerSecond));
		return controller;
	}

	public static final SynchronousPIDF mAutoAlignHeadingController = getAutoAlignHeadingController();
	public static final SynchronousPIDF mAutoAlignTranslationController = getAutoAlignTranslationController();

	public static final SynchronousPIDF mAutoHeadingController = getAutoAlignHeadingController();
	public static final SynchronousPIDF mAutoTranslationController = getAutoAlignTranslationController();

	public static final SynchronousPIDF mChoreoHeadingController = getChoreoHeadingController();
	public static final SynchronousPIDF mChoreoTranslationController = getChoreoTranslationController();

	public static final SynchronousPIDF mStayOnLineTranslationController = getAutoAlignTippyTranslationController();
	public static final SynchronousPIDF mStayOnLineHeadingController = getAutoAlignTippyHeadingController();

	public static final SwerveRequest.FieldCentric teleopRequest = new SwerveRequest.FieldCentric().withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
			.withDriveRequestType(DriveRequestType.OpenLoopVoltage);

	public static final SwerveRequest.FieldCentricFacingAngle teleopRequestFacingAngle = new SwerveRequest.FieldCentricFacingAngle()
			.withDriveRequestType(DriveRequestType.OpenLoopVoltage).withForwardPerspective(ForwardPerspectiveValue.BlueAlliance);

	private static final SwerveRequest.ApplyFieldSpeeds corFieldSpeedsRequest = new SwerveRequest.ApplyFieldSpeeds()
			.withDriveRequestType(DriveRequestType.OpenLoopVoltage);

	private static final PIDController corHeadingController = new PIDController(3.4, 0, 0.2);

	static {
		teleopRequestFacingAngle.HeadingController.setPID(6.95, 0, 0.123);
		teleopRequestFacingAngle.HeadingController.enableContinuousInput(-Math.PI, Math.PI);
		corHeadingController.enableContinuousInput(-Math.PI, Math.PI);
	}

	public static final boolean kUseFacingAngleControl = true;

	@Setter @Getter
	public static boolean choreoPointToPoint = false;

	@Setter
	public static boolean pointToPointActive = false;

	@Setter
	public static boolean robotOrientedActive = false;

	@Setter
	public static Supplier<Rotation2d> supplierDirection = null;
	public static Rotation2d targetDirection = null;

	private static final Debouncer spunUpDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kFalling);
	private static boolean hasInitiallySpunUp = false;

	static{
		SmartDashboard.putBoolean("Ignore Shift", false);
	}

	public static final UnaryOperator<SwerveRequest> teleopRequestUpdater = (SwerveRequest request) -> {
		// if (Robot.isReal() && Drive.mInstance.isSafetyEnabled() && !Shift.inGame())
		// 	return new SwerveRequest.FieldCentric().withVelocityX(0.0).withVelocityY(0.0).withRotationalRate(0.0);

		double xDesiredRaw = -ControlBoardConstants.mDriverController.getLeftY();
		double yDesiredRaw = -ControlBoardConstants.mDriverController.getLeftX();
		double rotDesiredRaw = -ControlBoardConstants.mDriverController.getRightX();
		double rotXRaw = -ControlBoardConstants.mDriverController.getRightY();
		double rotYRaw = -ControlBoardConstants.mDriverController.getRightX();

		double xFancy = getDeadbandedStick(xDesiredRaw);
		double yFancy = getDeadbandedStick(yDesiredRaw);
		double rotFancy = getDeadbandedStick(rotDesiredRaw);

		if ((Robot.isSimulation() && false) && !robotOrientedActive) {
			int station = DriverStation.getLocation().orElse(1);
			Translation2d driverStationLocation = new Translation2d(-0.28712379932403564, 6.643043041229248);
			if (station == 2)
				driverStationLocation = new Translation2d(-0.28712379932403564, 5.408360958099365);
			if (station == 3)
				driverStationLocation = new Translation2d(-0.28712379932403564, 2.1016836166381836);

			Translation2d robotTranslation = Drive.mInstance.getPose().getTranslation();
			Rotation2d driverToRobot = robotTranslation.minus(driverStationLocation).getAngle();

			Translation2d input = new Translation2d(xFancy, yFancy);
			Translation2d rotatedInput = input.rotateBy(driverToRobot);

			xFancy = rotatedInput.getX();
			yFancy = rotatedInput.getY();

			Translation2d rotInput = new Translation2d(rotXRaw, rotYRaw).rotateBy(driverToRobot);
			rotXRaw = rotInput.getX();
			rotYRaw = rotInput.getY();
		}

		SmartDashboard.putNumber("Sticks/hypot/raw", Math.hypot(xDesiredRaw, yDesiredRaw));

		double rightStickMag = Math.hypot(rotXRaw, rotYRaw);

		LinearVelocity maxSpeed = pointToPointActive
				? DriveConstants.kMaxSpeedSLOW
				: DriveConstants.kMaxSpeed;

		targetDirection = null;
		if (pointToPointActive || choreoPointToPoint) {
			targetDirection = supplierDirection.get();
			// targetDirection =
			// kPointToPointTarget.minus(Drive.mInstance.getPose().getTranslation()).getAngle();
		} else if (kUseFacingAngleControl && rightStickMag > ControlBoardConstants.stickDeadband && !robotOrientedActive) {
			targetDirection = new Rotation2d(rotXRaw, rotYRaw);
			if (RobotConstants.isRedAlliance) {
				targetDirection = targetDirection.plus(Rotation2d.k180deg);
			}
		}

		// Flip translation inputs for red alliance since BlueAlliance perspective is used
		if (RobotConstants.isRedAlliance) {
			xFancy = -xFancy;
			yFancy = -yFancy;
		}

		// Robot-oriented mode: rotate joystick inputs by robot heading so
		// translation is relative to the robot, works with or without auto-align
		double finalX = xFancy;
		double finalY = yFancy;
		if (robotOrientedActive) {
			Rotation2d heading = Drive.mInstance.getHeading();
			Translation2d rotated = new Translation2d(xFancy, yFancy).rotateBy(heading);
			finalX = rotated.getX();
			finalY = rotated.getY();
		}

		// If point-to-point is active, robot is at heading setpoint, and joysticks are untouched, brake
		boolean joysticksUntouched = Math.abs(xFancy) == 0.0 && Math.abs(yFancy) == 0.0 && Math.abs(rotFancy) == 0.0
				&& rightStickMag <= ControlBoardConstants.stickDeadband;

		if (targetDirection != null) {
			//if (pointToPointActive) {
			//	return applyCORAutoaim(
			//			maxSpeed.times(finalX).in(Units.MetersPerSecond),
			//			maxSpeed.times(finalY).in(Units.MetersPerSecond),
			//			targetDirection);
			//}

			return teleopRequestFacingAngle
					.withVelocityX(maxSpeed.times(finalX))
					.withVelocityY(maxSpeed.times(finalY))
					.withTargetDirection(targetDirection);
		} else {
			AngularVelocity maxRot = ControlBoardConstants.mDriverController.rightStick().getAsBoolean()
					? DriveConstants.kMaxAngularRateFAST
					: DriveConstants.kMaxAngularRate;

			return teleopRequest
					.withVelocityX(maxSpeed.times(finalX))
					.withVelocityY(maxSpeed.times(finalY))
					.withRotationalRate(maxRot.times(rotFancy).times(0.30));
		}
	};

	/**
	 * Computes COR-corrected field speeds for hub autoaim. Owns the full (vx, vy, omega)
	 * pipeline so the COR transform and commanded omega are in sync.
	 *
	 * <p>Near aligned (&lt;15° error): full COR at shooter — small corrections keep the
	 * launcher planted on target instead of jostling it sideways.
	 *
	 * <p>Far off (&gt;30° error): normal robot-center rotation — big gross spins would
	 * swing the chassis wildly if pivoting around the shooter offset.
	 */
	

	public static double getDeadbandedStick(double rawValue) {
		if (Math.abs(rawValue) < ControlBoardConstants.stickDeadband) {
			return 0.0;
		} else {
			double unsignedValue = (Math.abs(rawValue) - ControlBoardConstants.stickDeadband)
					/ (1.0 - ControlBoardConstants.stickDeadband);
			return (rawValue > 0 ? unsignedValue : -unsignedValue);
		}
	}

	public static final SwerveRequest.FieldCentric PIDToPoseRequest = new SwerveRequest.FieldCentric()
			.withDeadband(DriveConstants.kMaxSpeed
					.times(ControlBoardConstants.stickDeadband)
					.div(10.0))
			.withRotationalDeadband(DriveConstants.kMaxAngularRate
					.times(ControlBoardConstants.stickDeadband)
					.div(10.0))
			.withDriveRequestType(DriveRequestType.Velocity);

	public static final SwerveRequest.FieldCentric AutoPIDToPoseRequest = new SwerveRequest.FieldCentric()
			.withDeadband(DriveConstants.kMaxSpeed
					.times(ControlBoardConstants.stickDeadband)
					.div(40.0))
			.withRotationalDeadband(DriveConstants.kMaxAngularRate
					.times(ControlBoardConstants.stickDeadband)
					.div(40.0))
			.withDriveRequestType(DriveRequestType.Velocity);

	public static final UnaryOperator<SwerveRequest.FieldCentric> getPIDToPoseRequestUpdater(Pose2d targetPose) {
		return getPIDToPoseRequestUpdater(targetPose, mAutoAlignTranslationController, mAutoAlignHeadingController);
	}

	public static final UnaryOperator<SwerveRequest.FieldCentric> getPIDToPoseRequestUpdater(
			Pose2d targetPose, SynchronousPIDF translationController, SynchronousPIDF headingController) {
		return (SwerveRequest.FieldCentric request) -> {
			Pose2d currentPose = Drive.mInstance.getPose();
			Translation2d deltaTranslation = currentPose.getTranslation().minus(targetPose.getTranslation());
			LinearVelocity velocity = Units.MetersPerSecond
					.of(translationController.calculate(deltaTranslation.getNorm()));
			Rotation2d velocityDirection = deltaTranslation.getAngle();
			if (RobotConstants.isRedAlliance)
				velocityDirection = velocityDirection.plus(Rotation2d.k180deg);

			headingController.setSetpoint(Units.Radians.of(
					MathUtil.angleModulus(targetPose.getRotation().getRadians()))
					.in(Units.Rotations));

			LogUtil.recordPose2d("PID To Pose Updater/Target Pose", targetPose);
			// SmartDashboard.putNumber(
			// "PID To Pose Updater/Target Rotation",
			// MathUtil.angleModulus(targetPose.getRotation().getRadians()));
			// SmartDashboard.putNumber(
			// "PID To Pose Updater/Heading Contorller Setpoint",
			// headingController.getSetpoint());

			// SmartDashboard.putNumber("PID To Pose Updater/Controller Latest Output",
			// headingController.get());
			// SmartDashboard.putNumber("PID To Pose Updater/Controller Latest Error",
			// headingController.getError());
			// SmartDashboard.putString("PID To Pose Updater/Controller State",
			// headingController.getState());

			request.withVelocityX(velocity.times(velocityDirection.getCos()))
					.withVelocityY(velocity.times(velocityDirection.getSin()))
					.withRotationalRate(Units.RotationsPerSecond.of(
							headingController.calculate(Units.Radians.of(MathUtil.angleModulus(
									currentPose.getRotation().getRadians()))
									.in(Units.Rotations))));

			// SmartDashboard.putNumber("PID To Pose Updater/Linear Velocity",
			// velocity.in(Units.MetersPerSecond));
			// SmartDashboard.putNumber("PID To Pose Updater/Commanded X Velocity",
			// request.VelocityX);
			// SmartDashboard.putNumber("PID To Pose Updater/Commanded Y Velocity",
			// request.VelocityY);
			// SmartDashboard.putNumber("PID To Pose Updater/Rotational Rate",
			// request.RotationalRate);

			return request;
		};
	}

	public static final UnaryOperator<SwerveRequest.FieldCentric> getPIDToTranslationForwardRequestUpdater(
			Pose2d targetPose) {
		return (SwerveRequest.FieldCentric request) -> {
			Pose2d currentPose = Drive.mInstance.getPose();
			Translation2d deltaTranslation = currentPose.getTranslation().minus(targetPose.getTranslation());
			LinearVelocity velocity = Units.MetersPerSecond
					.of(mAutoAlignTranslationController.calculate(deltaTranslation.getNorm()));
			Rotation2d velocityDirection = deltaTranslation.getAngle();
			if (RobotConstants.isRedAlliance)
				velocityDirection = velocityDirection.plus(Rotation2d.k180deg);

			return request.withVelocityX(velocity.times(velocityDirection.getCos()))
					.withVelocityY(velocity.times(velocityDirection.getSin()))
					.withRotationalRate(Units.DegreesPerSecond.of(mAutoAlignHeadingController.calculate(currentPose
							.getRotation()
							.minus(deltaTranslation.getAngle().plus(Rotation2d.k180deg))
							.getDegrees())));
		};
	}

	public static final SwerveRequest.FieldCentric ChoreoRequest = new SwerveRequest.FieldCentric()
			.withDeadband(DriveConstants.kMaxSpeed
					.times(ControlBoardConstants.stickDeadband)
					.div(10.0))
			.withRotationalDeadband(DriveConstants.kMaxAngularRate
					.times(ControlBoardConstants.stickDeadband)
					.div(10.0))
			.withDriveRequestType(DriveRequestType.Velocity);

	public static final UnaryOperator<SwerveRequest.FieldCentric> getChoreoRequestUpdater(Pose2d targetPose) {
		return (SwerveRequest.FieldCentric request) -> {
			Pose2d currentPose = Drive.mInstance.getPose();
			Translation2d deltaTranslation = currentPose.getTranslation().minus(targetPose.getTranslation());
			LinearVelocity velocity = Units.MetersPerSecond
					.of(mChoreoTranslationController.calculate(deltaTranslation.getNorm()));
			Rotation2d velocityDirection = deltaTranslation.getAngle();
			if (RobotConstants.isRedAlliance)
				velocityDirection = velocityDirection.plus(Rotation2d.k180deg);

			return request.withVelocityX(velocity.times(velocityDirection.getCos()))
					.withVelocityY(velocity.times(velocityDirection.getSin()))
					.withRotationalRate(Units.DegreesPerSecond.of(mChoreoHeadingController.calculate(currentPose
							.getRotation()
							.minus(targetPose.getRotation())
							.getDegrees())));
		};
	}

	public static final SwerveRequest.RobotCentric RobotCentricRequest = new SwerveRequest.RobotCentric()
			.withDriveRequestType(DriveRequestType.Velocity);

	public static TrajectoryConfig getTrajectoryConfig() {
		return new TrajectoryConfig(DriveConstants.kMaxSpeed, DriveConstants.kMaxAcceleration);
	}

	public static final Time updatePreventTimePostPoseReset = Units.Seconds.of(0.1);

	public static final AngularVelocity maxVelocityStableThreshold = Units.DegreesPerSecond.of(10.0);
	public static final Angle maxPitchStableThreshold = Units.Degrees.of(5.0);

	public static final Translation2d[] moduleTranslations = {
			new Translation2d(TunerConstants.kFrontLeftXPos, TunerConstants.kFrontLeftYPos),
			new Translation2d(TunerConstants.kFrontRightXPos, TunerConstants.kFrontRightYPos),
			new Translation2d(TunerConstants.kBackLeftXPos, TunerConstants.kBackLeftYPos),
			new Translation2d(TunerConstants.kBackRightXPos, TunerConstants.kBackRightYPos)
	};
}
