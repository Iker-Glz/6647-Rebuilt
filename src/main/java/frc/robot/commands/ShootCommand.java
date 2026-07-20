package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import java.util.function.Supplier;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;
import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.Mock.Logger;
import org.littletonrobotics.frc2026.launcher.LaunchCalculator;
import org.littletonrobotics.frc2026.util.geometry.GeomUtil;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.util.ShooterPolynomial;
import frc.lib.util.Util;
import frc.robot.Robot;
import frc.robot.controlboard.ControlBoard;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intakeDeploy.IntakeDeploy;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.indexerTubes.IndexerTubes;
import frc.robot.subsystems.shooterIndexer.ShooterIndexer;
import lombok.experimental.ExtensionMethod;

@ExtensionMethod({ GeomUtil.class })
public class ShootCommand extends Command {
    protected final Supplier<Rotation2d> rotationSupplier;

	public ShootCommand(Supplier<Rotation2d> rotationSupplier) {
		this.rotationSupplier = rotationSupplier;
	    addRequirements(Intake.mInstance, IndexerTubes.mInstance, ShooterIndexer.mInstance, IntakeDeploy.mInstance);
    }

	public boolean shootReady() {
		boolean swerveReady = DriveConstants.inTolerance();
		return swerveReady;
	}

	@Override
	public void initialize() {
        DriveConstants.setSupplierDirection(rotationSupplier);
	}

	@Override
	public void execute() {
        DriveConstants.setSupplierDirection(rotationSupplier);
        // Timer timer = new Timer();
        if (shootReady()) {
            ControlBoard.mInstance.rumbleCommand(Units.Seconds.of(1)).schedule();;
            Intake.mInstance.setState(Intake.State.FUELING);
            IndexerTubes.mInstance.setState(IndexerTubes.State.FUELING);
            ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.SHOOTING);
            IntakeDeploy.mInstance.pulseCommand();//creo que los tendre que schedulear
            SmartDashboard.putBoolean("4xShooter/Shooting", true);

            if (Robot.isSimulation()/*&&timer.hasElapsed(1.5)*/) {
                SimFunc.shootSimFuel();
                SmartDashboard.putNumber("FuelSim/HeldOnShootStart", Robot.fuelSim.getHeldBalls());
                // timer.restart();
            }

        } else {
            Intake.mInstance.setState(Intake.State.IDLE);
		    IndexerTubes.mInstance.setState(IndexerTubes.State.IDLE);
            ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.IDLE);
            SmartDashboard.putBoolean("4xShooter/Shooting", false);
        }
    }

	@Override
	public void end(boolean interrupted) {
		Intake.mInstance.setState(Intake.State.IDLE);
		IndexerTubes.mInstance.setState(IndexerTubes.State.IDLE);
        ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.IDLE);
        IntakeDeploy.mInstance.deployCommand();
        SmartDashboard.putBoolean("4xShooter/Shooting", false);
	}

}