package frc.robot.commands;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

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
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.util.ShooterPolynomial;
import frc.lib.util.Util;
import frc.robot.Robot;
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
    private boolean wasShootReady = false;
    private boolean simShotFired = false;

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
        wasShootReady = false;
        simShotFired  = false;
	}

	@Override
	public void execute() {
        DriveConstants.setSupplierDirection(rotationSupplier);
        boolean isReady = shootReady();
        Timer timer = new Timer();
        if (shootReady()) {
            Intake.mInstance.setState(Intake.State.FUELING);
            IndexerTubes.mInstance.setState(IndexerTubes.State.FUELING);
            ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.SHOOTING);
            IntakeDeploy.mInstance.pulseCommand();
            SmartDashboard.putBoolean("4xShooter/Shooting", true);

            if (Robot.isSimulation()/*&&timer.hasElapsed(1.5)*/) {
                shootSimFuel();
                SmartDashboard.putNumber("FuelSim/HeldOnShootStart", Robot.fuelSim.getHeldBalls());
                // timer.restart();
            }

        } else {
            Intake.mInstance.setState(Intake.State.IDLE);
		    IndexerTubes.mInstance.setState(IndexerTubes.State.IDLE);
            ShooterIndexer.mInstance.applySetpoint(ShooterIndexer.IDLE);
            SmartDashboard.putBoolean("4xShooter/Shooting", false);
            simShotFired = false;
        }
        wasShootReady = isReady;
    }
    private void shootSimFuel() {
        // otra vex print en todo

        if (Robot.fuelSim.getHeldBalls() <= 0) {
            return;
        }

        Pose2d robotPose = Drive.mInstance.getPose();

        Translation3d shooterPos = new Translation3d(
            robotPose.getX() + 0.3 * Math.cos(robotPose.getRotation().getRadians()),
            robotPose.getY() + 0.3 * Math.sin(robotPose.getRotation().getRadians()),
            0.6
        );

        double shootVel = 0.0508/* radio rueda shooter en metros*/ * LaunchCalculator.getInstance().calculate().flywheelSpeedRadS();
        Robot.fuelSim.shoot(
            shooterPos,
            shootVel,
            LaunchCalculator.getInstance().calculate().hoodAngleDeg(),
            robotPose.getRotation().getRadians()+Math.PI
        );

        SmartDashboard.putNumber("FuelSim/HeldCount", Robot.fuelSim.getHeldBalls());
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