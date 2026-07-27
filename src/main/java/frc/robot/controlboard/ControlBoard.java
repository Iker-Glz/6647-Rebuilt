package frc.robot.controlboard;

import java.util.function.Supplier;

import org.littletonrobotics.frc2026.launcher.LaunchCalculator;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import static edu.wpi.first.units.Units.Volts;
import edu.wpi.first.units.Units;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.PS5Controller;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.io.MotorIO.Setpoint;
import frc.robot.commands.AutoIntakeCommand;
import frc.robot.commands.AutoPassCommand;
import frc.robot.commands.AutoallignThenShootCommand;
import frc.robot.commands.IntakeCommand;
import frc.robot.commands.ShootCommand;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.indexerTubes.IndexerTubes;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.Intake.State;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.rumble.MatchTime;
import frc.robot.subsystems.rumble.Rumble;
import frc.robot.subsystems.shooterIndexer.ShooterIndexer;
import frc.robot.subsystems.shooter.ShootCalculator;
import frc.robot.subsystems.shooter.Shooter;

public class ControlBoard extends SubsystemBase {
	public static final ControlBoard mInstance = new ControlBoard();

	private CommandPS5Controller driverps5 = ControlBoardConstants.mDriverPS5Controller;
	private CommandPS5Controller operatorps5 = ControlBoardConstants.mOperatorPS5Controller;
	private CommandXboxController driver = ControlBoardConstants.mDriverController;
	private CommandXboxController operator = ControlBoardConstants.mOperatorController;

	private final Rumble driverRumble = new Rumble(driver.getHID());
	private final Rumble operatorRumble = new Rumble(operator.getHID());

	public void configureBindings() {

		driver.back() //control xbox
		// driverps5.create() //control play5
				.onTrue(Commands.runOnce(
						() -> {
							Drive.mInstance.getGeneratedDrive().seedFieldCentric(Rotation2d.k180deg);
						}, Drive.mInstance)
						.ignoringDisable(true));

		driverControls();
	}

	public void driverControls() {
		// extra buttons
		// driver.leftStick()// left trigger extra
		// driver.rightStick()// right trigger extra
		// driver.button(7)// left middle
		// driver.button(8)// right middle 
		// driver.povDown()// left low
		// rumbleCommand(Units.Seconds.of(3))//rumble

		// autopass bump test test
		Command passBumpCommand = AutoPassCommand.autoPass(false, true);
		Command passTrenchCommand = AutoPassCommand.autoPass(false, false);
		Command passTrenchCommandWithTime = AutoPassCommand.autoPass(false, false, 0.7	);

		// auto intake
		Command autoIntakeCommand = AutoIntakeCommand.autoIntake(false);
		// agarrar pos del robot para el auto allign
		Supplier<Rotation2d> robotPosHead = () -> ShootCalculator.getInstance().getParameters().turretAngle().plus(Rotation2d.k180deg);

		// intake y exaust
		//driver.leftTrigger(0.25) //control xbox
		// driverps5.L2() //control play5
		//	 .whileTrue(new IntakeCommand(IntakeCommand.Action.INTAKE));
		//driver.leftBumper()
		//.whileTrue(new IntakeCommand(IntakeCommand.Action.SAVE));
		//driver.rightTrigger(0.1)
		//.whileTrue(new IntakeCommand(IntakeCommand.Action.FUELING));
		
		//Intake sin intake deploy
		driver.leftTrigger(0.25)
    		.onTrue(Intake.mInstance.setStateCommand(Intake.State.INTAKING))
    		.onFalse(Intake.mInstance.setStateCommand(Intake.State.IDLE));

		// auto intake
		// driver.leftBumper()//control xbox
		// // driverps5.L1()//control play5
		// 	.whileTrue(autoIntakeCommand
		// 	.alongWith(new IntakeCommand(IntakeCommand.Action.INTAKE)));

		// auto intake con autopass
		// driver.leftStick()
		// .whileTrue(
		// 		new SequentialCommandGroup(
		// 			new SequentialCommandGroup(
		// 			new ParallelDeadlineGroup(Commands.waitUntil(() -> AllianceFlipUtil.apply(Drive.mInstance.getPose()).getX() > 4.4), 
		// 			passTrenchCommandWithTime.asProxy()),
		// 			autoIntakeCommand.asProxy()
		// 		)
		// 		.alongWith(new IntakeCommand(IntakeCommand.Action.INTAKE))
		// 	));

		// driver.povDown()
		// 	.whileTrue(new IntakeCommand(IntakeCommand.Action.EXAUST));
	
	

		// main shooter
		// driver.rightTrigger(0.1)
		// // driverps5.R2() //control play5
		// 	.whileTrue(new AutoallignThenShootCommand(robotPosHead));

		// shoot con autopass 
		// driver.rightStick()//control xbox
		// // driverps5.povRight() //control play5
		// 	.whileTrue(
		// 		new SequentialCommandGroup(
		// 			new ParallelDeadlineGroup(Commands.waitUntil(() -> AllianceFlipUtil.apply(Drive.mInstance.getPose()).getX() < 3.4), 
		// 			passBumpCommand.asProxy()),
		// 			new AutoallignThenShootCommand(robotPosHead)
		// 		)
		// 	);

		// shooting sin auto allign solo por si acaso
		// driver.rightBumper()//control xbox
		// // driverps5.cross() //control play5
		// 	.whileTrue(new IntakeCommand(IntakeCommand.Action.FUELING));


		// autopass commands
		// driver.a()//control xbox
		// // driverps5.cross()
		// .whileTrue(passBumpCommand);
		// driver.b()//control xbox
		// // driverps5.circle()
		// .whileTrue(passTrenchCommand);


		// // activar y desactivar interpolaciones lo hare toggle?
		// driver.x()//control xbox
		// // driverps5.square()//control play5
		// 	.onTrue(Shooter.mInstance.setStateCommand(Shooter.State.SHOOTING));
		// driver.y()//control xbox
		// // driverps5.triangle()//control play5
		// 	.onTrue(Shooter.mInstance.setStateCommand(Shooter.State.IDLE));



		// retraer intake deploy por si acaso
		// driver.a()//control xbox
		// driverps5.cross()//control play5
		// 	.onTrue(IntakeDeploy.mInstance.retractCommand());

		// offsets hood por si acaso
		// operator.rightBumper()
		// 	.onTrue(new InstantCommand(()->LaunchCalculator.getInstance().incrementHoodAngleOffset(0.5)));
		// operator.leftBumper()
		// 	.onTrue(new InstantCommand(()->LaunchCalculator.getInstance().incrementHoodAngleOffset(-0.5)));

		for(double sec : ControlBoardConstants.timesOfRumble){
			MatchTime.teleopRemaining(sec)
    		.onTrue(driverRumble.pulse(5, 1.0, Units.Seconds.of(0.5), Units.Seconds.of(0.15)));
		}
	}

	public Command rumbleCommand(Time duration) {
		return Commands.sequence(
				Commands.runOnce(() -> {
					setRumble(true);
				}),
				Commands.waitSeconds(duration.in(Units.Seconds)),
				Commands.runOnce(() -> {
					setRumble(false);
				}))
				.handleInterrupt(() -> {
					setRumble(false);
					;
				});
	}

	public void setRumble(boolean on) {
		driver.getHID().setRumble(RumbleType.kBothRumble, on ? 1.0 : 0.0);
	}

}
