package frc.robot.autos.Main;

import java.util.function.Supplier;

import com.ctre.phoenix6.swerve.SwerveRequest;

import choreo.auto.AutoFactory;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.lib.util.FieldLayout;
import frc.robot.RobotConstants;
import frc.robot.autos.Utils.AutoHelpers;
import frc.robot.autos.Utils.AutoModeBase;
import frc.robot.commands.AutoPassCommand;
import frc.robot.commands.AutoallignThenShootCommand;
import frc.robot.commands.IntakeCommand;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.shooter.ShootCalculator;
import frc.robot.subsystems.shooter.Shooter;

public final class TrenchBumpR2C2 extends AutoModeBase {

    public TrenchBumpR2C2(AutoFactory factory) {
        super(factory, "TrenchBumpR2C2");

        AutoTrajectory path = trajectory("trenchbumpR2C2_");
		AutoTrajectory path2 = trajectory("trenchbumpR2C22");
		Pose2d startPose = FieldLayout.handleAllianceFlip(path.getInitialPose().get(), RobotConstants.isRedAlliance);

		Shooter.mInstance.setStateCommand(Shooter.State.SHOOTING);
		Command passTrenchCommand = AutoPassCommand.autoPass(false, false);
		Supplier<Rotation2d> robotPosHead = () -> ShootCalculator.getInstance().getParameters().turretAngle().plus(Rotation2d.k180deg);
		Supplier<AutoallignThenShootCommand> Shoot = () -> new AutoallignThenShootCommand(robotPosHead);

		path.atTime("intake").onTrue(new IntakeCommand(IntakeCommand.Action.INTAKE));
		path.atTime("stopIntake").onTrue(new IntakeCommand(IntakeCommand.Action.IDLE));
		// path.atTime("pass").onTrue(passTrenchCommand);
		path2.atTime("intake").onTrue(new IntakeCommand(IntakeCommand.Action.INTAKE));
		path2.atTime("stopIntake").onTrue(new IntakeCommand(IntakeCommand.Action.IDLE));
		// path2.atTime("pass").onTrue(passTrenchCommand);

        prepRoutine(
			AutoHelpers.resetPoseIfWithoutEstimate(startPose),
			cmdWithAccuracy(path),
			new ParallelDeadlineGroup(new WaitCommand(2), Shoot.get()).asProxy(),
			cmdWithAccuracy(path2),
			new ParallelDeadlineGroup(new WaitCommand(2), Shoot.get()).asProxy()
		);
    }
}