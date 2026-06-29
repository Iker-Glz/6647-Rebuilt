package frc.robot.commands;


import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.gamepieces.GamePieceOnFieldSimulation;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

import java.util.function.Supplier;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;
import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.Mock.Logger;
import org.littletonrobotics.frc2026.util.geometry.GeomUtil;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.util.ShooterPolynomial;
import frc.lib.util.Util;
import frc.robot.Robot;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.ballSim.BallSim;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.indexerTubes.IndexerTubes;
import frc.robot.subsystems.shooterIndexer.ShooterIndexer;
import lombok.experimental.ExtensionMethod;

@ExtensionMethod({ GeomUtil.class })
public class IntakeCommand extends Command {

    public enum Action {
        IDLE,
        INTAKE,
        EXAUST, 
        FUELING,
        SAVE
    }

    private static final double INTAKE_RADIUS = 0.6;//cambiar despues

    public Action action;

	public IntakeCommand(Action action) {
        this.action=action;
        addRequirements(Intake.mInstance, IndexerTubes.mInstance, ShooterIndexer.mInstance, IntakeDeploy.mInstance);
    }


	@Override
	public void initialize() {
        Intake.mInstance.setState(Intake.State.IDLE);
		IndexerTubes.mInstance.setState(IndexerTubes.State.IDLE);
        ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.IDLE);
	}

	@Override
	public void execute() {
        switch (action) {
            case IDLE:
                Intake.mInstance.setState(Intake.State.IDLE);
                IndexerTubes.mInstance.setState(IndexerTubes.State.IDLE);
                ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.IDLE);
                break;
            case INTAKE:
                Intake.mInstance.setState(Intake.State.INTAKING);
                IndexerTubes.mInstance.setState(IndexerTubes.State.FUELING);
                IntakeDeploy.mInstance.deployCommand();
				SmartDashboard.putBoolean("SmartDashboard/Intake/Intaking", true);
                if (Robot.isSimulation()) {
                    trySimIntake();
                }
                break;
            case EXAUST:
                Intake.mInstance.setState(Intake.State.OUTTAKING);
                IndexerTubes.mInstance.setState(IndexerTubes.State.OUTTAKING);
                ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.EXAUSTING);
                break;
            case FUELING:
                Intake.mInstance.setState(Intake.State.FUELING);
                IndexerTubes.mInstance.setState(IndexerTubes.State.FUELING);
                ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.SHOOTING);
                IntakeDeploy.mInstance.pulseCommand();
                SmartDashboard.putBoolean("4xShooter/Shooting", true);
                break;
        }
    }
    private void trySimIntake() {
        if (Robot.ballSim.getHeldBalls() >= 40) return;
        Pose2d robotPose = Drive.mInstance.getPose();

        Translation2d intakePos = robotPose.getTranslation().plus(
            new Translation2d(0.4, robotPose.getRotation()) // tamano del intake variable
        );

        GamePieceOnFieldSimulation closest = null;
        double closestDist = INTAKE_RADIUS;

        for (Translation2d ballPos : BallSim.FIELD_BALL_POSITIONS) {
        if (!BallSim.isBallAvailable(ballPos)) continue;

        double dist = robotPose.getTranslation().getDistance(ballPos);
        if (dist < INTAKE_RADIUS) {
            BallSim.collectBall(ballPos);
            Robot.ballSim.intake();// tenemos bola :)
            SmartDashboard.putNumber("BallSim/HeldCount", Robot.ballSim.getHeldBalls());
            break; // only intake one per loop
        }
    }
    }

	@Override
	public void end(boolean interrupted) {
		Intake.mInstance.setState(Intake.State.IDLE);
		IndexerTubes.mInstance.setState(IndexerTubes.State.IDLE);
        ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.IDLE);
        IntakeDeploy.mInstance.deployCommand();
        SmartDashboard.putBoolean("SmartDashboard/Intake/Intaking", false);
        SmartDashboard.putBoolean("4xShooter/Shooting", false);
	}

}