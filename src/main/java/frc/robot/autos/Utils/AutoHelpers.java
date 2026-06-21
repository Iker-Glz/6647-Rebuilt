package frc.robot.autos.Utils;

import choreo.auto.AutoFactory;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.units.DistanceUnit;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.lib.util.FieldLayout;
import frc.lib.util.FieldLayout.Branch;
import frc.lib.util.FieldLayout.Level;
import frc.lib.util.Stopwatch;
import frc.robot.RobotConstants;
import frc.robot.subsystems.drive.Drive;

import static edu.wpi.first.units.Units.Meters;

import java.util.Set;

import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;

public class AutoHelpers {
	public static Stopwatch stopwatch = new Stopwatch();

	public static String getName(AutoModeSelector mAutoModeSelector) {
		return mAutoModeSelector.getSelectedCommand().getName();
	}

	public static Command resetPoseIfWithoutEstimate(Pose2d pose) {
		return new WaitCommand(0);//Commands.runOnce(() -> Drive.mInstance.resetPose(AllianceFlipUtil.apply(pose)));
	}

	private static final Rotation2d[] SNAP_ANGLES_TRENCH = {
			Rotation2d.fromDegrees(0),
			Rotation2d.fromDegrees(180)
	};

	public static Rotation2d snapRotationTrench(Rotation2d rotation) {
		Rotation2d bestAngle = SNAP_ANGLES_TRENCH[0];
		double bestDiff = Math.abs(rotation.minus(SNAP_ANGLES_TRENCH[0]).getDegrees());
		for (int i = 1; i < SNAP_ANGLES_TRENCH.length; i++) {
			double diff = Math.abs(rotation.minus(SNAP_ANGLES_TRENCH[i]).getDegrees());
			if (diff < bestDiff) {
				bestDiff = diff;
				bestAngle = SNAP_ANGLES_TRENCH[i];
			}
		}
		return bestAngle;
	}

	private static final Rotation2d[] SNAP_ANGLES_45 = {
			//Rotation2d.fromDegrees(0),
			Rotation2d.fromDegrees(45),
			//Rotation2d.fromDegrees(90),
			Rotation2d.fromDegrees(135),
			//Rotation2d.fromDegrees(180),
			Rotation2d.fromDegrees(-135),
			//Rotation2d.fromDegrees(-90),
			Rotation2d.fromDegrees(-45)
	};

	public static Rotation2d snapRotation45(Rotation2d rotation) {
		Rotation2d bestAngle = SNAP_ANGLES_45[0];
		double bestDiff = Math.abs(rotation.minus(SNAP_ANGLES_45[0]).getDegrees());
		for (int i = 1; i < SNAP_ANGLES_45.length; i++) {
			double diff = Math.abs(rotation.minus(SNAP_ANGLES_45[i]).getDegrees());
			if (diff < bestDiff) {
				bestDiff = diff;
				bestAngle = SNAP_ANGLES_45[i];
			}
		}
		return bestAngle;
	}

	public static boolean shooting = false;
	public static void checkMarkers(AutoTrajectory trajectory) {
		

	}
}
