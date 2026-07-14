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
	public void periodic() {//cambiar de try for a for try para que si use todas las LL y si se crachea una es solo uan
		for (LimelightSubsystem<VisionIOLimelight> limelight : limelights) {
			try {
				limelight.periodic();
			} catch (Exception e) {
				SmartDashboard.putNumber(limelight.getName() + "/Crash", Timer.getFPGATimestamp());
				SmartDashboard.putString(limelight.getName() + "/Crash Exception", e.getMessage());
				SmartDashboard.putString(
						limelight.getName() + "/Crash Stacktrace", java.util.Arrays.toString(e.getStackTrace()));
			}
		}

		// Output aggregate telemetry
		int numStableCameras = getNumStableCameras();
		SmartDashboard.putNumber("Vision/Num Stable Cameras", numStableCameras);
		SmartDashboard.putBoolean("Vision/Any Camera Stable", numStableCameras > 0);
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