// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;

import choreo.auto.AutoFactory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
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
import frc.robot.subsystems.fuelSim.FuelSim;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.indexerTubes.IndexerTubes;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooterIndexer.ShooterIndexer;
import frc.robot.subsystems.vision.Vision;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;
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
	public static FuelSim fuelSim = new FuelSim();


	@Override
	public void robotInit() {
		Drive.mInstance.getGeneratedDrive().resetPose(new Pose2d(2.0, 2.0, new Rotation2d()));
		ControlBoard.mInstance.configureBindings();

		for (SubsystemBase s : new SubsystemBase[] {
			IntakeDeploy.mInstance,
			ShooterIndexer.mInstance,
			Intake.mInstance,
			Hood.mInstance,
			Shooter.mInstance,
			Drive.mInstance,
			IndexerTubes.mInstance,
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
	public void simulationInit() {
		Drive.mInstance.getGeneratedDrive().resetPose(new Pose2d(2.0, 2.0, new Rotation2d()));

		boolean autoResetField = false; // dejar en falso

		if (autoResetField) {
            SimulatedArena.getInstance().resetFieldForAuto();
        }

        fuelSim = new FuelSim();
        fuelSim.reset();
	}
	@Override
	public void simulationPeriodic() {
		SimulatedArena.getInstance().simulationPeriodic();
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
			Pose2d robotPose2d = Drive.mInstance.getPose();
			Pose3d robotPose3d = new Pose3d(
				robotPose2d.getX(),
				robotPose2d.getY(),
				0.0,
				new Rotation3d(0, 0, robotPose2d.getRotation().getRadians())
			);
			if (Robot.isSimulation()) {
				Translation2d robotVelocity = Drive.mInstance.getFieldRelativeVelocity();
				fuelSim.update(robotPose3d, robotVelocity);
			}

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
		if(Robot.isSimulation()){
    		fuelSim = new FuelSim();
			fuelSim.reset();
		}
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
