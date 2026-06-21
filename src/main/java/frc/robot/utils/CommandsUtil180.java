package frc.robot.utils;

import static edu.wpi.first.units.Units.RadiansPerSecond;

import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.function.Supplier;

//import com.pathplanner.lib.auto.AutoBuilder.TriFunction;

import choreo.auto.AutoTrajectory;
import choreo.trajectory.Trajectory;
import choreo.trajectory.TrajectorySample;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.Subsystem;

/**
 * Utility class for creating and manipulating Commands. Wraps some functionality of
 * {@link edu.wpi.first.wpilibj2.command.Commands}.
 */
public class CommandsUtil180 {

  /**
   * Creates a new command that runs multiple commands sequentially. If only one Command is given, then it
   * will be returned unchanged (and not wrapped in another command).
   * @param commands The commands to include in the group.
   * @return The command group.
   */
  public static Command sequence(List<Command> commands) {
    return sequence(commands.stream().toArray(Command[]::new));
  }

  /**
   * Creates a new command that runs multiple commands sequentially. If only one Command is given, then it
   * will be returned unchanged (and not wrapped in another command).
   * @param commands The commands to include in the group.
   * @return The command group.
   */
  public static Command sequence(Command... commands) {
    if (commands.length == 1) return commands[0];

    return Commands.sequence(commands);
  }

  public static Command parallel(List<Command> commands) {
    return Commands.parallel(commands.stream().toArray(Command[]::new));
  }

  /*
  public static <SampleType extends TrajectorySample<SampleType>> TriFunction<Pose2d, SampleType, Double, ChassisSpeeds> choreoSwerveController(
      PIDController xController, PIDController yController, PIDController rotationController) {
    rotationController.enableContinuousInput(-Math.PI, Math.PI);
    return (pose, referenceState, rotationOverride) -> {
      double angularVelocity = referenceState.getChassisSpeeds().omegaRadiansPerSecond;
      double heading = referenceState.getPose().getRotation().getRadians();

      if (rotationOverride != null) {
        angularVelocity = 0;
        heading = rotationOverride;
      }

      double xFF = referenceState.getChassisSpeeds().vxMetersPerSecond;
      double yFF = referenceState.getChassisSpeeds().vyMetersPerSecond;
      double rotationFF = angularVelocity;

      double xFeedback = xController.calculate(pose.getX(), referenceState.getPose().getX());
      double yFeedback = yController.calculate(pose.getY(), referenceState.getPose().getY());
      double rotationFeedback =
          rotationController.calculate(pose.getRotation().getRadians(), heading);

      if (rotationOverride != null) {
        rotationFeedback = ChoreoHelpers.cap(rotationFeedback, DriveConstants.kMaxAngularRate.in(RadiansPerSecond));
      }

      return ChassisSpeeds.fromFieldRelativeSpeeds(
          xFF + xFeedback, yFF + yFeedback, rotationFF + rotationFeedback, pose.getRotation());
    };
  }
     */
}