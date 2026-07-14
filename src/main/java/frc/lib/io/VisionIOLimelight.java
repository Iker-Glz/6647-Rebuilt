package frc.lib.io;

import org.littletonrobotics.frc2026.Mock.Logger;

import com.ctre.phoenix6.Utils;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.lib.bases.LimelightSubsystem.LimelightConfig;
import frc.lib.util.LimelightHelpers;
import frc.lib.util.LimelightHelpers.PoseEstimate;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.LimelightConstants;

public class VisionIOLimelight extends VisionIO {
	private Pose2d latestEstimate = new Pose2d();
	private Time latestEstimateTime = Units.Seconds.of(0.0);
	private LimelightConfig config = new LimelightConfig();

	private Rotation2d lastHeadingForOmega = new Rotation2d();
	private double lastHeadingTimestamp = Timer.getFPGATimestamp();
	protected StructPublisher<Pose2d> mt2 = NetworkTableInstance.getDefault()
			.getTable("SmartDashboard/Vision")
			.getStructTopic("MT2 Pose", Pose2d.struct)
			.publish();

	protected StructPublisher<Pose2d> mt = NetworkTableInstance.getDefault()
			.getTable("SmartDashboard/Vision")
			.getStructTopic("MT Pose", Pose2d.struct)
			.publish();

	@Override
	public void setLatestEstimate(PoseEstimate poseEstimate, int minTagNum) {
		if (poseEstimate == null) {
			SmartDashboard.putNumber(config.name + "/Tag Count", -1);
			SmartDashboard.putString(config.name + "/Reject Reason", "null estimate");
			return;
		}
		SmartDashboard.putNumber(config.name + "/FGPA Timestamp", Timer.getFPGATimestamp());
		SmartDashboard.putNumber(config.name + "/Tag Count", poseEstimate.tagCount);
		Logger.recordOutput("Limelights/"+config.name, poseEstimate.pose);
		// SmartDashboard.putNumber(config.name + "/Tag Area", poseEstimate.avgTagArea);
		// SmartDashboard.putNumber(config.name + "/Tag Dist", poseEstimate.avgTagDist);
		// SmartDashboard.putNumber(config.name + "/Timestamp", poseEstimate.timestampSeconds);
		// SmartDashboard.putNumber(config.name + "/Phoenix Timestamp", Utils.getCurrentTimeSeconds());
		
		SmartDashboard.putNumber(
				config.name + "/Estimate to FGPA Timestamp", Utils.fpgaToCurrentTime(poseEstimate.timestampSeconds));
		if (poseEstimate.tagCount < minTagNum) {
			SmartDashboard.putString(config.name + "/Reject Reason", "below min tag count");
			return;
		}

		String rejectReason = getRejectReason(poseEstimate);
		SmartDashboard.putString(config.name + "/Reject Reason", rejectReason == null ? "accepted" : rejectReason);
		if (rejectReason != null) {
			return;
		}
		
		latestEstimate = poseEstimate.pose;
		latestEstimateTime = Units.Seconds.of(poseEstimate.timestampSeconds);
		mt2.set(poseEstimate.pose);
		Drive.mInstance.addVisionUpdate(
				poseEstimate.pose,
				Units.Seconds.of(poseEstimate.timestampSeconds),
				computeStdDevs(poseEstimate));
	}
	private String getRejectReason(PoseEstimate estimate) {
		if (Math.abs(estimateAngularVelocityRadPerSec()) > LimelightConstants.kMaxAngularVelocityRadPerSec) {
			return "spinning too fast";
		}
		if (!isWithinField(estimate.pose)) {
			return "pose outside field";
		}
		if (estimate.tagCount == 1
				&& estimate.rawFiducials.length == 1
				&& estimate.rawFiducials[0].ambiguity > LimelightConstants.kSingleTagAmbiguityThreshold) {
			return "single tag ambiguity too high";
		}
		return null;
	}

	private boolean isWithinField(Pose2d pose) {//para captar error de limelight para que no se muera la torreta
		double margin = LimelightConstants.kFieldBoundaryMarginMeters;
		return pose.getX() >= -margin && pose.getX() <= LimelightConstants.kFieldLengthMeters + margin
				&& pose.getY() >= -margin && pose.getY() <= LimelightConstants.kFieldWidthMeters + margin;
	}

	private double estimateAngularVelocityRadPerSec() {
		Rotation2d currentHeading = Drive.mInstance.getPose().getRotation();
		double now = Timer.getFPGATimestamp();
		double dt = now - lastHeadingTimestamp;
		double omega = dt > 1e-6 ? currentHeading.minus(lastHeadingForOmega).getRadians() / dt : 0.0;
		lastHeadingForOmega = currentHeading;
		lastHeadingTimestamp = now;
		return omega;
	}

	private Vector<N3> computeStdDevs(PoseEstimate estimate) {
		double base = LimelightConstants.enabledVisionStdDevs.get(0, 0);
		double distanceFactor = Math.max(estimate.avgTagDist, 0.1); // guard against 0m collapsing trust to zero
		double tagCountFactor = Math.sqrt(estimate.tagCount);
		double xyStdDev = MathUtil.clamp(
				(base * distanceFactor) / tagCountFactor,
				LimelightConstants.kMinStdDev,
				LimelightConstants.kMaxStdDev);
		return VecBuilder.fill(xyStdDev, xyStdDev, 99999.0);
	}

	public Pose2d getLatestEstimate() {
		return latestEstimate;
	}

	public Time getLatestEstimateTime() {
		return latestEstimateTime;
	}

	@Override
	public void update() {
		updateGyro();
		setLatestEstimate(LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(config.name), 1);

		SmartDashboard.putBoolean(config.name + "/Disabled", disabled);
	}

	@Override
	public void disable(boolean disable) {
		super.disable(disable);

		if (disabled) {
			LimelightHelpers.setPipelineIndex(config.name, LimelightConstants.kDisabledPipeline);
		} else {
			LimelightHelpers.setPipelineIndex(config.name, LimelightConstants.kEnabledPipeline);
		}
	}

	private void updateGyro() {

		Rotation2d theta = Drive.mInstance.getPose().getRotation();
		LimelightHelpers.SetRobotOrientation(config.name, theta.getDegrees(), 0, 0, 0, 0, 0);
		//System.out.println("update gyro");
	}

	public void updateConfig(LimelightConfig config) {
		this.config = config;
	}
}
