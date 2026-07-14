package frc.lib.bases;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N3;
// import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.io.VisionIOLimelight;
import frc.lib.logging.LoggedTracer;
import frc.lib.util.LimelightHelpers;
import frc.robot.Robot;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.LimelightConstants;
import edu.wpi.first.units.measure.Time;

public class LimelightSubsystem<IO extends VisionIOLimelight> extends SubsystemBase {
	public final IO io;
	private final String name;
	
	private Time lastPoseTime = Units.Seconds.of(0.0);
	private long numPoseStableUpdates = 0;

	public LimelightSubsystem(LimelightConfig config, IO io) {
		super(config.name);
		this.io = io;
		this.name = config.name;

		if (Robot.isReal()) {
			LimelightHelpers.setCameraPose_RobotSpace(
					config.name,
					config.robotToCameraOffset.getX(),
					config.robotToCameraOffset.getY(),
					config.robotToCameraOffset.getZ(),
					Math.toDegrees(config.robotToCameraOffset.getRotation().getX()),//para evitar errores con import
					Math.toDegrees(config.robotToCameraOffset.getRotation().getY()),
					Math.toDegrees(config.robotToCameraOffset.getRotation().getZ()));
		}
		this.io.updateConfig(config);
	}

	@Override
	public void periodic() {
		io.update();
		updatePoseStability();
		outputTelemetry();
	}

	private void updatePoseStability() {//cambio la comparacion de pos
		Time ioPoseTime = io.getLatestEstimateTime();
		if (ioPoseTime.gt(lastPoseTime)) {
			Pose2d ioPose = io.getLatestEstimate();
			if (Drive.mInstance.getPose().getTranslation().getDistance(ioPose.getTranslation())
					< LimelightConstants.agreedTranslationUpdateEpsilon.in(edu.wpi.first.units.Units.Meters)) {
				numPoseStableUpdates++;
			} else {
				numPoseStableUpdates = 0;
			}
		}
		lastPoseTime = ioPoseTime;
	}

	public void disable(boolean disable) {
		io.disable(disable);
	}

	public boolean getDisabled() {
		return io.getDisabled();
	}

	public long getNumPoseStableUpdates() {
		return numPoseStableUpdates;
	}

	public boolean getPoseStable() {
		return numPoseStableUpdates > LimelightConstants.agreedTranslationUpdatesThreshold;
	}

	public void outputTelemetry() {
		LoggedTracer.record("Vision");
		SmartDashboard.putNumber(name + "/Num Stable Updates", numPoseStableUpdates);
		SmartDashboard.putBoolean(name + "/Pose Stable", getPoseStable());
	}

	public static class LimelightConfig {
		public String name = "no-name-assigned";
		public Pose3d robotToCameraOffset = new Pose3d();
		public Vector<N3> aprilTagVisionStdDevs = VecBuilder.fill(0.3, 0.3, 99999.0);
	}
}