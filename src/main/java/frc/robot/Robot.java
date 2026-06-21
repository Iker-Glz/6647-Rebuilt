// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;

import choreo.auto.AutoFactory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Threads;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.logging.LogUtil.GcStatsCollector;
import frc.lib.logging.LoggedTracer;
import frc.lib.util.Stopwatch;
import frc.robot.autos.Utils.AutoHelpers;
import frc.robot.autos.Utils.AutoModeSelector;
import frc.robot.commands.IntakeCommand;
import org.littletonrobotics.frc2026.Mock.RobotState;
import frc.robot.controlboard.ControlBoard;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.indexerTubes.IndexerTubes;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooterIndexer.ShooterIndexer;
import frc.robot.subsystems.vision.Vision;

import org.ironmaple.simulation.SimulatedArena;
import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.Mock.Logger;
import org.littletonrobotics.frc2026.util.FullSubsystem;
import org.littletonrobotics.frc2026.util.PhoenixUtil;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;

import com.ctre.phoenix6.swerve.SwerveRequest;

public class Robot extends TimedRobot {
	private Command mAutonomousCommand;
	private AutoModeSelector mAutoModeSelector;
	private GcStatsCollector mGcStatsCollector = new GcStatsCollector();
	public static final Stopwatch autoTimer = new Stopwatch();
	private static String mPreviousAutoName;


	@Override
	public void robotInit() {
		ControlBoard.mInstance.configureBindings();

	for (SubsystemBase s : new SubsystemBase[] {
			IntakeDeploy.mInstance, // Intake Pivot
			ShooterIndexer.mInstance, // Indexer
			Intake.mInstance, // IntakeDexer
			Hood.mInstance,
			Shooter.mInstance,
			Drive.mInstance,
			IndexerTubes.mInstance
	}) {
		SmartDashboard.putData(s);
	}
		RobotConstants.mAutoFactory = new AutoFactory(
				Drive.mInstance::getPose,
				Drive.mInstance.getGeneratedDrive()::resetPose,
				Drive.mInstance::followChoreoTrajectory,
				true,
				Drive.mInstance);

		mAutoModeSelector = new AutoModeSelector(RobotConstants.mAutoFactory);
		if (mAutoModeSelector.getSelectedCommand() != null) {
			mPreviousAutoName = mAutoModeSelector.getSelectedCommand().getName();
		}
		SmartDashboard.putData(IntakeDeploy.getInstance());

		SmartDashboard.putData("Auto Mode Selector", mAutoModeSelector.getAutoChooser());
	}

	@Override
	public void robotPeriodic() {
		LoggedTracer.reset();


		try {
			Threads.setCurrentThreadPriority(true, 4);
			double commandSchedulerStart = Timer.getTimestamp();
			CommandScheduler.getInstance().run();
			double commandSchedulerEnd = Timer.getTimestamp();
			LoggedTracer.record("Commands");
			FullSubsystem.runAllPeriodicAfterScheduler();
			LoggedTracer.record("PeriodicAfterScheduler");
			PhoenixUtil.refreshAll();
			LoggedTracer.record("PhoenixRefresh");
			Drive.mInstance.updateAutoTurboWindow();
			mGcStatsCollector.update();

			Threads.setCurrentThreadPriority(false, 0);
		} catch (Exception e) {
			System.out.println(e.toString());
			SmartDashboard.putString("Logged Robot/Latest Error", e.getMessage());
			throw e;
		}
	}

	@Override
	public void autonomousInit() {
		mAutonomousCommand = mAutoModeSelector.getSelectedCommand();
		autoTimer.start();

		if (mAutonomousCommand != null) {
			mAutonomousCommand.schedule();
		}

		Drive.mInstance.setSafetyEnabled(false);
		Drive.mInstance.startAutoTurboWindowIfEnabled();
	}

	@Override
	public void autonomousPeriodic() {
	}

	@Override
	public void autonomousExit() {
		mAutoModeSelector.getAutoChooser().select("Nothing");

		new IntakeCommand(IntakeCommand.Action.IDLE);

		autoTimer.reset();
	}

	@Override
	public void teleopInit() {
		if (mAutonomousCommand != null) {
			mAutonomousCommand.cancel();
		}

		CommandScheduler.getInstance().clearComposedCommands();

		Drive.mInstance.setSwerveRequest(new SwerveRequest.ApplyFieldSpeeds());

		if(DriverStation.getMatchTime() > 5.0){
			Shift.isPracticeMatch = true;
		}
	}

	@Override
	public void disabledPeriodic() {
	
	}
	@Override
	public void testInit() {
		CommandScheduler.getInstance().cancelAll();
	}
}
