package frc.robot.subsystems.drive;

import choreo.trajectory.SwerveSample;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.BaseUnits;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.util.simulation.MapleSimSwerveDrivetrain;
import frc.robot.Robot;
import frc.robot.Telemetry;

import static edu.wpi.first.units.Units.Degrees;

import java.util.function.UnaryOperator;

import org.littletonrobotics.frc2026.Mock.Logger;

public class Drive extends SubsystemBase {
	public static final Drive mInstance = new Drive();

	private SwerveDriveState lastReadState;
	private SwerveRequest driveRequest = DriveConstants.teleopRequest;
	private final GeneratedDrivetrain drivetrain = TunerConstants.createDrivetrain();
	private boolean safetyEnabled = true;
	private final Telemetry telemetry = new Telemetry(DriveConstants.kMaxSpeed.baseUnitMagnitude());
	private Time lastPoseResetTime = BaseUnits.TimeUnit.of(0.0);

	// Turbo drive current limit
	private static final double NORMAL_STATOR_LIMIT_AMPS = 60.0;
	private static final double TURBO_STATOR_LIMIT_AMPS = 100.0;
	private static final double AUTO_TURBO_DURATION_SECONDS = 3.0;
	private boolean turboEnabled = false;
	private double autoTurboDisableTimestamp = -1.0;

	// Odometry standard deviations: normal vs when robot is tilted
	private static final double TILT_THRESHOLD_DEGREES = 4.0;
	private static final Matrix<N3, N1> NORMAL_ODOM_STD_DEVS = VecBuilder.fill(0.1, 0.1, 0.1);
	private static final Matrix<N3, N1> TILTED_ODOM_STD_DEVS = VecBuilder.fill(50.0, 50.0, 0.1);
	private boolean wasTilted = false;

	public void setSafetyEnabled(boolean enabled) {
		this.safetyEnabled = enabled;
	}

	public boolean isSafetyEnabled() {
		return safetyEnabled;
	}

	private StructPublisher<Pose3d> mechanismPublisher = NetworkTableInstance.getDefault()
			.getStructTopic("Mechanisms/Drivetrain", Pose3d.struct)
			.publish();

	private final Field2d elasticPose = new Field2d();

	private Drive() {
		lastReadState = drivetrain.getState();
		drivetrain.setDefaultCommand(drivetrain.applyRequest(() -> {
			driveRequest = DriveConstants.teleopRequestUpdater.apply(driveRequest);
			return driveRequest;
		}));

		if (!Robot.isReal()) {
			drivetrain.resetPose((new Pose2d(new Translation2d(2, 2), Rotation2d.fromDegrees(90.0))));
		}

		drivetrain.getOdometryThread().setThreadPriority(31);
		choreoThetaController.enableContinuousInput(-Math.PI, Math.PI);
	}

	public GeneratedDrivetrain getGeneratedDrive() {
		return drivetrain;
	}

	@Override
	public void periodic() {
		if (Robot.isSimulation()) {
			// drivetrain.periodic(); //A bug causes the drivetrain periodic to not be
			// called automatically probably due to maplesim
		}
		lastReadState = drivetrain.getState();

		// Cap swerve odometry trust when robot is tilted (pitch or roll > 5 degrees)
		double pitchDeg = Math.abs(drivetrain.getPigeon2().getPitch().getValue().in(Units.Degrees));
		double rollDeg = Math.abs(drivetrain.getPigeon2().getRoll().getValue().plus(Degrees.of(180)).in(Units.Degrees));
		boolean isTilted = pitchDeg > TILT_THRESHOLD_DEGREES || rollDeg > TILT_THRESHOLD_DEGREES;

		if (isTilted != wasTilted) {
			drivetrain.setStateStdDevs(isTilted ? TILTED_ODOM_STD_DEVS : NORMAL_ODOM_STD_DEVS);
			wasTilted = isTilted;
		}

		Logger.recordOutput("Drive/IsTilted", isTilted);
		Logger.recordOutput("Drive/PitchDeg", pitchDeg);
		Logger.recordOutput("Drive/RollDeg", rollDeg);

		outputTelemetry();
	}

	Field2d elasticField = new Field2d();
	public void outputTelemetry() {
		mechanismPublisher.set(new Pose3d(getPose()));
		telemetry.telemeterize(lastReadState);
		SmartDashboard.putData("Drive", this);
		elasticPose.setRobotPose(getPose());
		SmartDashboard.putData("Elastic Field 2D", elasticPose);
		SmartDashboard.putNumber("DriveDebug/Acceleration", drivetrain.getAcceleration().in(Units.MetersPerSecondPerSecond));
		Command currentCommand = getCurrentCommand();
		if(currentCommand != null) {
			Logger.recordOutput("SmartDashboard/Drive/.command", currentCommand.getName());
		}
		SwerveDriveState state = drivetrain.getState();
		SwerveModuleState[] desiredStates = drivetrain.getState().ModuleTargets;
		double avgTargetVelocity = (Math.abs(desiredStates[0].speedMetersPerSecond)
				+ Math.abs(desiredStates[1].speedMetersPerSecond)
				+ Math.abs(desiredStates[2].speedMetersPerSecond)
				+ Math.abs(desiredStates[3].speedMetersPerSecond)) / 4.0;
		Logger.recordOutput("SwerveTuning/TargetVelocity", avgTargetVelocity);
		double avgCurrentVelocity = (Math.abs(state.ModuleStates[0].speedMetersPerSecond)
				+ Math.abs(state.ModuleStates[1].speedMetersPerSecond)
				+ Math.abs(state.ModuleStates[2].speedMetersPerSecond)
				+ Math.abs(state.ModuleStates[3].speedMetersPerSecond)) / 4.0;
		Logger.recordOutput("SwerveTuning/CurrentVelocity", avgCurrentVelocity);
		elasticField.setRobotPose(getPose());
		SmartDashboard.putData(elasticField);
	}

	@Override
	public void initSendable(SendableBuilder builder) {
		builder.addDoubleProperty(
				"Pitch Velocity Degrees Per Second",
				() -> drivetrain
						.getPigeon2()
						.getAngularVelocityYDevice()
						.getValue()
						.in(Units.DegreesPerSecond),
				null);
		builder.addDoubleProperty(
				"Pitch Degrees",
				() -> drivetrain.getPigeon2().getPitch().getValue().in(Units.Degrees),
				null);

		builder.addDoubleProperty(
				"Roll Velocity Degrees Per Second",
				() -> drivetrain
						.getPigeon2()
						.getAngularVelocityXDevice()
						.getValue()
						.in(Units.DegreesPerSecond),
				null);
		builder.addDoubleProperty(
				"Roll Degrees",
				() -> drivetrain.getPigeon2().getRoll().getValue().in(Units.Degrees),
				null);

		addModuleToBuilder(builder, 0);
		addModuleToBuilder(builder, 1);
		addModuleToBuilder(builder, 2);
		addModuleToBuilder(builder, 3);
	}

	private void addModuleToBuilder(SendableBuilder builder, int module) {
		builder.addDoubleProperty(
				"ModuleStates/" + module + "/Drive/Volts",
				() -> drivetrain
						.getModules()[module]
						.getDriveMotor()
						.getMotorVoltage()
						.getValue()
						.in(Units.Volts),
				null);

		builder.addDoubleProperty(
				"ModuleStates/" + module + "/Rotation/Volts",
				() -> drivetrain
						.getModules()[module]
						.getSteerMotor()
						.getMotorVoltage()
						.getValue()
						.in(Units.Volts),
				null);

		builder.addDoubleProperty(
				"ModuleStates/" + module + "/Drive/Stator Current",
				() -> drivetrain
						.getModules()[module]
						.getDriveMotor()
						.getStatorCurrent()
						.getValue()
						.in(Units.Amps),
				null);

		builder.addDoubleProperty(
				"ModuleStates/" + module + "/Drive/Temperature Celsius",
				() -> drivetrain
						.getModules()[module]
						.getDriveMotor()
						.getDeviceTemp()
						.getValue()
						.in(Units.Celsius),
				null);

		builder.addDoubleProperty(
				"ModuleStates/" + module + "/Rotation/Stator Current",
				() -> drivetrain
						.getModules()[module]
						.getSteerMotor()
						.getStatorCurrent()
						.getValue()
						.in(Units.Amps),
				null);

		builder.addDoubleProperty(
				"ModuleStates/" + module + "/Drive/Supply Current",
				() -> drivetrain
						.getModules()[module]
						.getDriveMotor()
						.getSupplyCurrent()
						.getValue()
						.in(Units.Amps),
				null);

		builder.addDoubleProperty(
				"ModuleStates/" + module + "/Rotation/Supply Current",
				() -> drivetrain
						.getModules()[module]
						.getSteerMotor()
						.getSupplyCurrent()
						.getValue()
						.in(Units.Amps),
				null);

		builder.addDoubleProperty(
				"ModuleStates/" + module + "/Rotation/Temperature Celsius",
				() -> drivetrain
						.getModules()[module]
						.getSteerMotor()
						.getDeviceTemp()
						.getValue()
						.in(Units.Celsius),
				null);
	}

	public SwerveDriveState getState() {
		return drivetrain.getState();
	}

	public Pose2d getPose() {
		Pose2d simPose = drivetrain.getSimPose();
		if (simPose != null) {
			return simPose;
		}
		return lastReadState.Pose;
	}

	public void setSwerveRequest(SwerveRequest request) {
		driveRequest = request;
    	drivetrain.setControl(request);
	}

	public Command followSwerveRequestCommand(
			SwerveRequest request, UnaryOperator<SwerveRequest> updater) {
		return run(() -> setSwerveRequest(updater.apply(request)))
				.handleInterrupt(() -> setSwerveRequest(new SwerveRequest.FieldCentric()));
	}

	public void followCitrusChoreoTrajectory(SwerveSample sample) {
		setSwerveRequest(
				DriveConstants.getPIDToPoseRequestUpdater(sample.getPose()).apply(DriveConstants.PIDToPoseRequest));
	}

	private final PIDController choreoXController = new PIDController(6, 0, 0);
    private final PIDController choreoYController = new PIDController(6, 0, 0);
    private final PIDController choreoThetaController = new PIDController(7, 0, 0);
	public void followChoreoTrajectory(SwerveSample sample) {
                    Logger.recordOutput("SmartDashboard/Choreo/ExpectedPose", sample.getPose());
                        Pose2d pose = getPose();

                        ChassisSpeeds targetSpeeds = sample.getChassisSpeeds();
                        targetSpeeds.vxMetersPerSecond += choreoXController.calculate(pose.getX(), sample.x);
                        targetSpeeds.vyMetersPerSecond += choreoYController.calculate(pose.getY(), sample.y);
						if(!DriveConstants.isChoreoPointToPoint()) {
							targetSpeeds.omegaRadiansPerSecond += choreoThetaController.calculate(
                                pose.getRotation().getRadians(), sample.heading);
						}else{
							targetSpeeds.omegaRadiansPerSecond = choreoThetaController.calculate(
                                pose.getRotation().getRadians(), DriveConstants.supplierDirection.get().getRadians());
						}                        

                        setSwerveRequest(new SwerveRequest.ApplyFieldSpeeds()
                                .withSpeeds(targetSpeeds)
                                .withWheelForceFeedforwardsX(sample.moduleForcesX())
                                .withWheelForceFeedforwardsY(sample.moduleForcesY())
                                .withDriveRequestType(SwerveModule.DriveRequestType.Velocity));
	}

	public void addVisionUpdate(Pose2d pose, Time timestamp) {
		getGeneratedDrive().addVisionMeasurement(pose, timestamp.in(Units.Seconds));
	}

	public void addVisionUpdate(Pose2d pose, Time timestamp, Matrix<N3, N1> stdDevs) {
		getGeneratedDrive().addVisionMeasurement(pose, timestamp.in(Units.Seconds), stdDevs);
	}

	public void resetPose(Pose2d pose) {
		getGeneratedDrive().resetPose(pose);
		lastPoseResetTime = Units.Seconds.of(Utils.getCurrentTimeSeconds())
				.plus(DriveConstants.updatePreventTimePostPoseReset);
	}

	public Command resetPoseCmd(Pose2d pose) {
		return Commands.runOnce(() -> resetPose(pose));
	}

	public boolean getPitchStable() {
		return drivetrain.getPigeon2().getAngularVelocityYDevice().getValue()
				.abs(Units.DegreesPerSecond) < DriveConstants.maxVelocityStableThreshold.in(Units.DegreesPerSecond)
				&& drivetrain.getPigeon2().getPitch().getValue()
						.abs(BaseUnits.AngleUnit) < DriveConstants.maxPitchStableThreshold.in(BaseUnits.AngleUnit);
	}

	public boolean getRollStable() {
		return drivetrain.getPigeon2().getAngularVelocityXDevice().getValue()
				.abs(Units.DegreesPerSecond) < DriveConstants.maxVelocityStableThreshold.in(Units.DegreesPerSecond)
				&& drivetrain.getPigeon2().getRoll().getValue()
						.abs(BaseUnits.AngleUnit) < DriveConstants.maxPitchStableThreshold.in(BaseUnits.AngleUnit);
	}

	public boolean getStable() {
		ChassisSpeeds speeds = getState().Speeds;
		return getPitchStable()
				&& getRollStable()
				&& Units.MetersPerSecond.of(Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond))
						.lte(DriveConstants.kScoringTranslationMaxSpeed)
				&& Units.RadiansPerSecond.of(speeds.omegaRadiansPerSecond).lte(DriveConstants.kScoringRotationMaxSpeed);
	}

	public MapleSimSwerveDrivetrain getSimDrivetrain() {
		return drivetrain.mapleSimSwerveDrivetrain;
	}

	public ChassisSpeeds getRobotRelativeSpeeds() {
		return getState().Speeds;
	}
	
	public Translation2d getFieldRelativeVelocity() {
		ChassisSpeeds speeds = getFieldRelativeSpeeds();

		return new Translation2d(
			speeds.vxMetersPerSecond,
			speeds.vyMetersPerSecond
		);
	}

	public Rotation2d getHeading() {
		return getState().Pose.getRotation();
	}

	public ChassisSpeeds getFieldRelativeSpeeds() {
		return ChassisSpeeds.fromRobotRelativeSpeeds(getState().Speeds, getHeading());
	}

	public void stop() {
		setSwerveRequest(new SwerveRequest.FieldCentric());
	}

	/**
	 * Stops the drive and turns the modules to an X arrangement to resist movement.
	 * The modules will
	 * return to their normal orientations the next time a nonzero velocity is
	 * requested.
	 */
	public void stopWithX() {
		setSwerveRequest(new SwerveRequest.SwerveDriveBrake());
	}

	/**
	 * Stops the drive and turns the modules to an X arrangement to resist movement.
	 * The modules will
	 * return to their normal orientations the next time a nonzero velocity is
	 * requested.
	 */
	public Command stopCommand() {
		return Commands.runOnce(()->setSwerveRequest(new SwerveRequest.FieldCentric()));
	}

	/**
	 * Sets the drive stator current limit on all 4 drive motors.
	 *
	 * @param amps Stator current limit in amps.
	 */
	public void setDriveStatorCurrentLimitAmps(double amps) {
		CurrentLimitsConfigs config = new CurrentLimitsConfigs()
				.withStatorCurrentLimit(amps)
				.withStatorCurrentLimitEnable(true)
				.withSupplyCurrentLimit(45)
				.withSupplyCurrentLimitEnable(true);
		for (SwerveModule<?, ?, ?> module : drivetrain.getModules()) {
			((com.ctre.phoenix6.hardware.TalonFX) module.getDriveMotor()).getConfigurator().apply(config);
		}
	}

	/**
	 * Enables or disables turbo drive (100A stator current limit vs normal 60A).
	 *
	 * @param enabled True for turbo (100A), false for normal (60A).
	 */
	public void setTurboDriveCurrentLimitEnabled(boolean enabled) {
		if (enabled == turboEnabled) return;
		turboEnabled = enabled;
		setDriveStatorCurrentLimitAmps(enabled ? TURBO_STATOR_LIMIT_AMPS : NORMAL_STATOR_LIMIT_AMPS);
		Logger.recordOutput("Drive/TurboEnabled", turboEnabled);
	}

	/**
	 * Starts the auto turbo window if the SmartDashboard toggle is enabled.
	 * Boosts to 100A for {@link #AUTO_TURBO_DURATION_SECONDS} then reverts.
	 */
	public void startAutoTurboWindowIfEnabled() {
		if (SmartDashboard.getBoolean("Drive/AutoTurboEnabled", false)) {
			setTurboDriveCurrentLimitEnabled(true);
			autoTurboDisableTimestamp = Timer.getFPGATimestamp() + AUTO_TURBO_DURATION_SECONDS;
		}
	}

	/**
	 * Call from robotPeriodic to auto-disable the turbo window after the timer expires.
	 */
	public void updateAutoTurboWindow() {
		if (autoTurboDisableTimestamp > 0 && Timer.getFPGATimestamp() >= autoTurboDisableTimestamp) {
			setTurboDriveCurrentLimitEnabled(false);
			autoTurboDisableTimestamp = -1.0;
		}
	}
}
