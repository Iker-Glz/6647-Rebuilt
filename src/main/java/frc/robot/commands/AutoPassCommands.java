package frc.robot.commands;

import java.util.Set;

import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

import frc.robot.trajectories.FollowYLineSwerveRequestCommand;
import frc.robot.trajectories.PIDToPoseCommand;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj2.command.Command;  
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import frc.robot.Robot;
import frc.robot.autos.Utils.AutoHelpers;
import frc.robot.subsystems.drive.Drive;

public class AutoPassCommands {

    private static final Translation2d[] TRENCH_CENTERS = {
			FieldConstants.RightTrench,
			FieldConstants.LeftTrench,
			AllianceFlipUtil.forceApply(FieldConstants.LeftTrench),
			AllianceFlipUtil.forceApply(FieldConstants.RightTrench),
            new Translation2d(FieldConstants.RightTrench.getX(), FieldConstants.RightTrench.getY()),
			new Translation2d(FieldConstants.LeftTrench.getX(), FieldConstants.LeftTrench.getY())
	};

	private static Translation2d[] BUMP_CENTERS = {
			new Translation2d(FieldConstants.RightTrench.getX(), 5.536086559295654),
			new Translation2d(FieldConstants.LeftTrench.getX(), 2.513244390487671),
			new Translation2d(),
			new Translation2d()

	};
	static {
		BUMP_CENTERS[2] = AllianceFlipUtil.forceApply(BUMP_CENTERS[0]);
		BUMP_CENTERS[3] = AllianceFlipUtil.forceApply(BUMP_CENTERS[1]);
	}

    public Command autoPassTrench() {
		return new DeferredCommand(
				() -> {
					Pose2d pose = Drive.mInstance.getPose();

					// Find the closest trench center
					Translation2d closestCenter = TRENCH_CENTERS[0];
					double minDistance = pose.getTranslation().getDistance(closestCenter);
					for (int i = 1; i < TRENCH_CENTERS.length; i++) {
						double distance = pose.getTranslation().getDistance(TRENCH_CENTERS[i]);
						if (distance < minDistance) {
							minDistance = distance;
							closestCenter = TRENCH_CENTERS[i];
						}
					}

					double targetY = closestCenter.getY();
					double x_c = closestCenter.getX();

					// Trench length is 2.4m, so ends are at x_c +/- 1.2m
					double gateStartX = x_c - 1.2;
					double gateEndX = x_c + 1.2;

					// 3. Determine Direction (Are we closer to the "Exit" side?)
					double distToStart = Math.abs(pose.getX() - gateStartX);
					double distToEnd = Math.abs(pose.getX() - gateEndX);

					boolean reversed = distToEnd < distToStart;

					// 4. Configure Target Pose and Velocity
					double targetX;
					double velocityX;

					if (reversed) {
						// Closer to end: Start at End, Drive Negative (Backwards)
						targetX = gateEndX;
						velocityX = -5.0;
					} else {
						// Closer to start: Start at Start, Drive Positive (Forwards)
						targetX = gateStartX;
						velocityX = 5.0;
					}

					Rotation2d targetRotation = AutoHelpers.snapRotation(pose.getRotation(), AutoHelpers.SNAP_ANGLES_TRENCH);
					Command traversal = new FollowYLineSwerveRequestCommand(targetY, velocityX, targetRotation)
							.withTimeout(1.0);

					if (pose.getX() > gateStartX && pose.getX() < gateEndX) {
						return traversal;
					}

					Pose2d approachPose = new Pose2d(targetX, targetY, targetRotation);

					return new PIDToPoseCommand(approachPose, Centimeters.of(25.0), Degrees.of(15)).andThen(traversal);
				},
				Set.of(Drive.mInstance));
	}

	public static Command autoPassBump(boolean forceAllianceFlip) {
    return new DeferredCommand(
        () -> {
            Pose2d pose = Drive.mInstance.getPose();

            Translation2d[] centersToUse = forceAllianceFlip
                ? new Translation2d[] {
                    AllianceFlipUtil.apply(BUMP_CENTERS[0]),
                    AllianceFlipUtil.apply(BUMP_CENTERS[1])
                  }
                : Robot.isReal()?new Translation2d[] {
                    BUMP_CENTERS[0],
                    BUMP_CENTERS[1]
                  }:new Translation2d[] {
                    TRENCH_CENTERS[4],
                    TRENCH_CENTERS[5]
                  };

            Translation2d closestCenter = centersToUse[0];
            double minDistance = pose.getTranslation().getDistance(closestCenter);
            for (int i = 1; i < centersToUse.length; i++) {
                double distance = pose.getTranslation().getDistance(centersToUse[i]);
                if (distance < minDistance) {
                    minDistance = distance;
                    closestCenter = centersToUse[i];
                }
            }

            double targetY = closestCenter.getY();
            double x_c = closestCenter.getX();
            double gateStartX = x_c - 1.2;
            double gateEndX = x_c + 1.2;

            System.out.println("gateStartX: " + gateStartX + " gateEndX: " + gateEndX);
            System.out.println("Robot X: " + pose.getX());
            System.out.println("Already inside gate: " + (pose.getX() > gateStartX && pose.getX() < gateEndX));

            double distToStart = Math.abs(pose.getX() - gateStartX);
            double distToEnd = Math.abs(pose.getX() - gateEndX);
            boolean reversed = distToEnd < distToStart;

            System.out.println("reversed: " + reversed);

            double targetX = reversed ? gateEndX : gateStartX;
            double velocityX = reversed ? -5.0 : 5.0;

            Rotation2d targetRotation = Robot.isReal()?AutoHelpers.snapRotation(pose.getRotation(), AutoHelpers.SNAP_ANGLES_45):AutoHelpers.snapRotation(pose.getRotation(), AutoHelpers.SNAP_ANGLES_TRENCH);
            System.out.println("targetRotation: " + targetRotation);
            System.out.println("targetX: " + targetX + " targetY: " + targetY);

            Command traversal = new FollowYLineSwerveRequestCommand(targetY, velocityX, targetRotation)
                .withTimeout(1.0);

            if (pose.getX() > gateStartX && pose.getX() < gateEndX) {
                return traversal;
            }

            Pose2d approachPose = new Pose2d(targetX, targetY, targetRotation);
            return new PIDToPoseCommand(approachPose, Units.Centimeters.of(25.0), Units.Degrees.of(15))
                .andThen(traversal);
        },
        Set.of(Drive.mInstance));
}
    
}
