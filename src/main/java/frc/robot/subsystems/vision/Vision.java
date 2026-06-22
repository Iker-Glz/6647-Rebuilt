package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.bases.LimelightSubsystem;
import frc.lib.io.VisionIOLimelight;

public class Vision extends SubsystemBase {
	public static final Vision mInstance = new Vision();
	
	private final LimelightSubsystem<VisionIOLimelight>[] limelights;

	@SuppressWarnings("unchecked")
	private Vision() {
		// Initialize array of Limelights
		limelights = (LimelightSubsystem<VisionIOLimelight>[]) 
			new LimelightSubsystem[LimelightConstants.kLimelightConfigs.length];
		
		for (int i = 0; i < LimelightConstants.kLimelightConfigs.length; i++) {
			limelights[i] = new LimelightSubsystem<>(
				LimelightConstants.kLimelightConfigs[i],
				LimelightConstants.getVisionIO()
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
	
	public void disableAll(boolean disable) {
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			limelight.disable(disable);
		}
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