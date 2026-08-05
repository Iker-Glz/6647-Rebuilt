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
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.fuelSim.FuelSim;
import frc.robot.subsystems.fuelSim.FuelSimConstants;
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
                //IntakeDeploy.mInstance.deployCommand().schedule();
				SmartDashboard.putBoolean("SmartDashboard/Intake/Intaking", true);
                SimFunc.intakeSimFuel();
                break;
            case EXAUST:
                Intake.mInstance.setState(Intake.State.OUTTAKING);
                IndexerTubes.mInstance.setState(IndexerTubes.State.OUTTAKING);
                ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.EXAUSTING);
                SimFunc.exaustSimFuel();
                break;
            case FUELING:
                Intake.mInstance.setState(Intake.State.INTAKING);
                IndexerTubes.mInstance.setState(IndexerTubes.State.FUELING);
                ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.SHOOTING);
                IntakeDeploy.mInstance.pulseCommand().schedule();
                SimFunc.shootSimFuel();
                SmartDashboard.putBoolean("4xShooter/Shooting", true);
                break;
            case SAVE:
                IntakeDeploy.mInstance.retractCommand().schedule();
                break;
        }
    }

	@Override
	public void end(boolean interrupted) {
		Intake.mInstance.setState(Intake.State.IDLE);
		IndexerTubes.mInstance.setState(IndexerTubes.State.IDLE);
        ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.IDLE);
        // IntakeDeploy.mInstance.deployCommand().schedule();
        SmartDashboard.putBoolean("SmartDashboard/Intake/Intaking", false);
        SmartDashboard.putBoolean("4xShooter/Shooting", false);
	}

}