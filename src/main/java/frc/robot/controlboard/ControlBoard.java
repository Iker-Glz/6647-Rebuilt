package frc.robot.controlboard;

import org.littletonrobotics.frc2026.launcher.LaunchCalculator;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.IntakeCommand;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.indexerTubes.IndexerTubes;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.Intake.State;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.shooterIndexer.ShooterIndexer;

public class ControlBoard extends SubsystemBase {
	public static final ControlBoard mInstance = new ControlBoard();

	private CommandXboxController driver = ControlBoardConstants.mDriverController;
	private CommandXboxController operator = ControlBoardConstants.mOperatorController;

	public void configureBindings() {

		driver.back()
				.onTrue(Commands.runOnce(
						() -> {
							Drive.mInstance.getGeneratedDrive().seedFieldCentric(Rotation2d.k180deg);
						}, Drive.mInstance)
						.ignoringDisable(true));

		driverControls();
	}

	public void driverControls() {
		driver.leftTrigger(0.1)
			 .whileTrue(new IntakeCommand(IntakeCommand.Action.INTAKE)
			 .alongWith(IntakeDeploy.mInstance.deployCommand()));

		driver.povDown()
			.onTrue(new IntakeCommand(IntakeCommand.Action.EXAUST));
	
		driver.rightTrigger(0.1)
			.onTrue(new IntakeCommand(IntakeCommand.Action.FUELING)
			.alongWith(IntakeDeploy.mInstance.pulseCommand()));
		driver.a()
			.onTrue(Hood.mInstance.setStateCommand(Hood.State.SHOOTING));
		driver.x()
			.onTrue(Hood.mInstance.setStateCommand(Hood.State.IDLE));
		// driver.x().onTrue(Commands.runOnce(() -> {
		// 	IntakeDeploy.mInstance.setState(IntakeDeploy.State.PULSING);
		// }, IntakeDeploy.mInstance));

		operator.a()
			.onTrue(IntakeDeploy.mInstance.retractCommand());
			driver.rightBumper()
			.onTrue(new InstantCommand(()->LaunchCalculator.getInstance().addHoodTuner()));
		driver.leftBumper()
			.onTrue(new InstantCommand(()->LaunchCalculator.getInstance().substractHoodTuner()));

	}
	public void TunerControls(){
		driver.a()
			.onTrue(Hood.mInstance.setStateCommand(Hood.State.SHOOTING));
		driver.x()
			.onTrue(Hood.mInstance.setStateCommand(Hood.State.IDLE));
		driver.rightTrigger(0.1)
			.onTrue(new InstantCommand(()->LaunchCalculator.getInstance().addFlywheelTuner()));
		driver.leftTrigger(0.1)
			.onTrue(new InstantCommand(()->LaunchCalculator.getInstance().substractFlywheelTuner()));
		driver.rightBumper()
			.onTrue(new InstantCommand(()->LaunchCalculator.getInstance().addHoodTuner()));
		driver.leftBumper()
			.onTrue(new InstantCommand(()->LaunchCalculator.getInstance().substractHoodTuner()));
	}

}
