package frc.lib.io;

import org.littletonrobotics.frc2026.Mock.Logger;

import com.ctre.phoenix6.Utils;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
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
		if (poseEstimate.tagCount >= minTagNum) {
			latestEstimate = poseEstimate.pose;
			latestEstimateTime = Units.Seconds.of(poseEstimate.timestampSeconds);
			mt2.set(poseEstimate.pose);
			Drive.mInstance.getGeneratedDrive();
			Drive.mInstance.addVisionUpdate(
					poseEstimate.pose,
					Units.Seconds.of(poseEstimate.timestampSeconds),
					LimelightConstants.enabledVisionStdDevs.times(poseEstimate.avgTagDist));
		}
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
