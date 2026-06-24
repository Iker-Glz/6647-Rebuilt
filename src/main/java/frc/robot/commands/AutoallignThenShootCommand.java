package frc.robot.commands;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

import java.util.function.Supplier;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;
import org.littletonrobotics.frc2026.FieldConstants;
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
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.shooterIndexer.ShooterIndexer;
import lombok.experimental.ExtensionMethod;

@ExtensionMethod({ GeomUtil.class })
public class AutoallignThenShootCommand extends ShootCommand {

	public AutoallignThenShootCommand(Supplier<Rotation2d> rotationSupplier) {
		super(rotationSupplier);
	}

	@Override
	public void initialize() {
		super.initialize();
		DriveConstants.pointToPointActive = true;
	}

	@Override
	public void end(boolean interrupted) {
		super.end(interrupted);
		DriveConstants.pointToPointActive = false;
	}

	

}