package frc.robot.subsystems.vision;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import frc.lib.bases.LimelightSubsystem.LimelightConfig;
import frc.lib.io.VisionIOLimelight;
import frc.lib.io.VisionIOLimelightSim;
import frc.robot.Robot;
import frc.robot.RobotConstants;

import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;

public class LimelightConstants {
	public static final int kEnabledPipeline = 0;
	public static final int kDisabledPipeline = 1;
	public static final Vector<N3> enabledVisionStdDevs = VecBuilder.fill(0.3, 0.3, 99999.0);

	// Array of Limelight configurations
	public static final LimelightConfig[] kLimelightConfigs;

	public static final AprilTagFieldLayout kFieldLayout =
    AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField); //esta es la welded esta bien amenos que sea la de andymark ver en comp k2026RebuiltAndymark

	public static final double kFieldLengthMeters = kFieldLayout.getFieldLength();
	public static final double kFieldWidthMeters = kFieldLayout.getFieldWidth();
	public static final double kFieldBoundaryMarginMeters = 0.5; // tolerate slight overshoot before rejecting

	public static final double kMaxAngularVelocityRadPerSec = Units.Radians.convertFrom(720, Units.Degrees);
	public static final double kSingleTagAmbiguityThreshold = 0.3;//cambiar si la pos esta mal

	public static final double kMinStdDev = 0.1;
	public static final double kMaxStdDev = 10.0;

	static {
		kLimelightConfigs = new LimelightConfig[3];
		
		
		// Front
		kLimelightConfigs[0] = createConfig(
			"limelight-shooter",
			new Pose3d(
				new Translation3d(Units.Inches.of(-0.319004), Units.Inches.of(0), Units.Inches.of(0.185635)),
				new Rotation3d(Units.Degree.of(60), Units.Degree.of(0), Units.Degree.of(180))
			)
		);
		 
		
		// Right
		kLimelightConfigs[1] = createConfig(
			"limelight-right",
			new Pose3d(
				new Translation3d(Units.Inches.of(-3.22), Units.Inches.of(-9.443), Units.Inches.of(9.127)),
				new Rotation3d(Units.Degree.of(0), Units.Degree.of(-12.0), Units.Degree.of(-156.0))
			)
		);
		
		// Left
		kLimelightConfigs[2] = createConfig(
			"limelight-left",
			new Pose3d(
				new Translation3d(Units.Inches.of(3.22), Units.Inches.of(9.443), Units.Inches.of(9.127)),
				new Rotation3d(Units.Degree.of(0), Units.Degree.of(-12.0), Units.Degree.of(24.0))
			)
		);
		
	}

	private static LimelightConfig createConfig(String name, Pose3d robotToCameraOffset) {
		LimelightConfig config = new LimelightConfig();
		config.name = name;
		config.robotToCameraOffset = robotToCameraOffset;
		config.aprilTagVisionStdDevs = enabledVisionStdDevs;
		return config;
	}

	public static final VisionIOLimelight getVisionIO() {
		if (Robot.isReal()) {
			return new VisionIOLimelight();
		} else {
			return new VisionIOLimelightSim();
		}
	}

	public static final int agreedHeadingUpdatesThreshold = 100;
	//public static final Angle agreedHeadingUpdateEpsilon = Units.Degrees.of(2.0);
	public static final int agreedTranslationUpdatesThreshold = 100;
	public static final Distance agreedTranslationUpdateEpsilon = Units.Centimeters.of(10.0);
}