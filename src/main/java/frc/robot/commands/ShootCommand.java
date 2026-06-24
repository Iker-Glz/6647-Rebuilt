package frc.robot.commands;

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
    private final Supplier<Rotation2d> rotationSupplier;

	public ShootCommand(Supplier<Rotation2d> rotationSupplier) {
		this.rotationSupplier = rotationSupplier;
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
        if (shootReady()) {
            new IntakeCommand(IntakeCommand.Action.FUELING);

        } else {
            new IntakeCommand(IntakeCommand.Action.IDLE);

        }
    }

	@Override
	public void end(boolean interrupted) {
		new IntakeCommand(IntakeCommand.Action.IDLE);
	}

}