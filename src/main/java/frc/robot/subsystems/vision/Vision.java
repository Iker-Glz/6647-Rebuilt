package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.bases.LimelightSubsystem;
import frc.lib.io.VisionIOLimelight;
import frc.lib.util.FieldLayout;
import frc.lib.util.LimelightHelpers;
import frc.lib.util.LimelightHelpers.RawFiducial;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

public class Vision extends SubsystemBase {
	public static final Vision mInstance = new Vision();
	
	private final LimelightSubsystem<VisionIOLimelight>[] limelights;

	private static final double LIMELIGHT_TIMEOUT_SECS = 1.0;
	private final double[] lastHbValues;
	private final double[] lastHbChangeTimes;
	private final Debouncer[] limelightConnectedDebouncers;
	private final Alert[] limelightDisconnectedAlerts;

	/** Tracks the last time each AprilTag ID was detected, for time-based expiry. */
	private final Map<Integer, Double> lastTagDetectionTimes = new HashMap<>();

	/** How long (seconds) a tag stays in the published array after last being seen. */
	private static final double TAG_VISIBILITY_TIMEOUT_SECS = 0.5;

	/** Publishes the array of visible AprilTag Pose3Ds to NetworkTables. */
	private final StructArrayPublisher<Pose3d> visibleTagPosesPublisher =
		NetworkTableInstance.getDefault()
			.getStructArrayTopic("SmartDashboard/Vision/AprilTagPoses", Pose3d.struct)
			.publish();

	/** Reusable list and backing array to avoid per-cycle allocations. */
	private final List<Pose3d> mVisibleTagPoses = new ArrayList<>();
	private Pose3d[] mVisibleTagPosesArray = new Pose3d[0];

	@SuppressWarnings("unchecked")
	private Vision() {
		// Initialize array of Limelights
		limelights = (LimelightSubsystem<VisionIOLimelight>[])
			new LimelightSubsystem[LimelightConstants.kLimelightConfigs.length];

		int n = LimelightConstants.kLimelightConfigs.length;
		lastHbValues = new double[n];
		lastHbChangeTimes = new double[n];
		limelightConnectedDebouncers = new Debouncer[n];
		limelightDisconnectedAlerts = new Alert[n];

		for (int i = 0; i < n; i++) {
			limelights[i] = new LimelightSubsystem<>(
				LimelightConstants.kLimelightConfigs[i],
				LimelightConstants.getVisionIO()
			);
			lastHbChangeTimes[i] = Timer.getFPGATimestamp();
			limelightConnectedDebouncers[i] = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
			limelightDisconnectedAlerts[i] = new Alert(
				LimelightConstants.kLimelightConfigs[i].name + " disconnected!",
				Alert.AlertType.kError
			);
		}
	}

	@Override
	public void periodic() {
		try {
			// Update all limelights (each tracks its own stability)
			for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
				limelight.periodic();
			}
			
			// Collect visible AprilTag IDs from all Limelights
			updateVisibleAprilTags();
			
			// Publish the array of recently-visible AprilTag Pose3Ds
			publishVisibleTagPoses();

			// Update limelight disconnection alerts
			updateLimelightAlerts();

			// Output aggregate telemetry
			int numStableCameras = getNumStableCameras();
			SmartDashboard.putNumber("Vision/Num Stable Cameras", numStableCameras);
			SmartDashboard.putBoolean("Vision/Any Camera Stable", numStableCameras > 0);
		} catch (Exception e) {
			SmartDashboard.putNumber("Vision/Crash", Timer.getFPGATimestamp());
			SmartDashboard.putString("Vision/Crash Exception", e.getMessage());
			SmartDashboard.putString("Vision/Crash Stacktrace", e.getStackTrace().toString());
		}
	}

	private void updateLimelightAlerts() {
		double now = Timer.getFPGATimestamp();
		for (int i = 0; i < LimelightConstants.kLimelightConfigs.length; i++) {
			String llName = LimelightConstants.kLimelightConfigs[i].name;
			double hb = LimelightHelpers.getLimelightNTDouble(llName, "hb");
			if (hb != lastHbValues[i]) {
				lastHbValues[i] = hb;
				lastHbChangeTimes[i] = now;
			}
			boolean connected = (now - lastHbChangeTimes[i]) < LIMELIGHT_TIMEOUT_SECS;
			limelightDisconnectedAlerts[i].set(!limelightConnectedDebouncers[i].calculate(connected));
		}
	}

	/**
	 * For each Limelight, reads the raw fiducials from the latest PoseEstimate
	 * and records the detection time for each visible AprilTag ID.
	 */
	private void updateVisibleAprilTags() {
		double now = Timer.getFPGATimestamp();

		for (int i = 0; i < LimelightConstants.kLimelightConfigs.length; i++) {
			String limelightName = LimelightConstants.kLimelightConfigs[i].name;
			RawFiducial[] fiducials = LimelightHelpers.getRawFiducials(limelightName);

			for (RawFiducial fiducial : fiducials) {
				lastTagDetectionTimes.put(fiducial.id, now);
			}
		}
	}

	private static final AprilTagFieldLayout kAprilTagMap =
			AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

	/**
	 * Builds and publishes an array of Pose3Ds for all AprilTags that have been
	 * detected within the visibility timeout window.
	 */
	private void publishVisibleTagPoses() {
		double now = Timer.getFPGATimestamp();
		mVisibleTagPoses.clear();

		for (Map.Entry<Integer, Double> entry : lastTagDetectionTimes.entrySet()) {
			if (now - entry.getValue() < TAG_VISIBILITY_TIMEOUT_SECS) {
				Optional<Pose3d> tagPose = kAprilTagMap.getTagPose(entry.getKey());
				tagPose.ifPresent(mVisibleTagPoses::add);
			}
		}

		if (mVisibleTagPosesArray.length != mVisibleTagPoses.size()) {
			mVisibleTagPosesArray = new Pose3d[mVisibleTagPoses.size()];
		}
		visibleTagPosesPublisher.set(mVisibleTagPoses.toArray(mVisibleTagPosesArray));
		SmartDashboard.putNumber("Vision/Visible Tag Count", mVisibleTagPoses.size());
	}

	public Pose2d getMostRecentPose() {
		Time maxTime = Units.Seconds.of(0.0);
		Pose2d mostRecentPose = new Pose2d();
		
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			Time currentTime = limelight.io.getLatestEstimateTime();
			if (currentTime.gt(maxTime)) {
				maxTime = currentTime;
				mostRecentPose = limelight.io.getLatestEstimate();
			}
		}
		
		return mostRecentPose;
	}

	public Time getLastUpdateTime() {
		Time maxTime = Units.Seconds.of(0.0);
		
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			Time currentTime = limelight.io.getLatestEstimateTime();
			if (currentTime.gt(maxTime)) {
				maxTime = currentTime;
			}
		}
		
		return maxTime;
	}

	public Pose2d getLatestUpdate() {
		return getMostRecentPose();
	}

	public int getNumStableCameras() {
		int count = 0;
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			if (limelight.getPoseStable()) {
				count++;
			}
		}
		return count;
	}

	public boolean anyPoseStable() {
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			if (limelight.getPoseStable()) {
				return true;
			}
		}
		return false;
	}

	public boolean allPosesStable() {
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			if (!limelight.getPoseStable()) {
				return false;
			}
		}
		return true;
	}

	public boolean anyTagVisible() {
		for (int i = 0; i < LimelightConstants.kLimelightConfigs.length; i++) {
			if (LimelightHelpers.getTV(LimelightConstants.kLimelightConfigs[i].name)) {
				return true;
			}
		}
		return false;
	}
	
	public void disableAll(boolean disable) {
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			limelight.disable(disable);
		}
	}

	public void setFiducialIDFilters(int[] validIDs) {
		for (int i = 0; i < LimelightConstants.kLimelightConfigs.length; i++) {
			LimelightHelpers.SetFiducialIDFiltersOverride(
				LimelightConstants.kLimelightConfigs[i].name, validIDs);
		}
	}

	public void clearFiducialIDFilters() {
		setFiducialIDFilters(new int[]{});
	}
	
	// Get a specific Limelight by index if needed
	public LimelightSubsystem<VisionIOLimelight> getLimelight(int index) {
		if (index >= 0 && index < limelights.length) {
			return limelights[index];
		}
		return null;
	}
	
	// Get all Limelights
	public LimelightSubsystem<VisionIOLimelight>[] getLimelights() {
		return limelights;
	}
}