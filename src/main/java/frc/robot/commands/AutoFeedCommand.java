package frc.robot.commands;

import java.util.function.Supplier;

import org.littletonrobotics.frc2026.util.geometry.GeomUtil;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import lombok.experimental.ExtensionMethod;

@ExtensionMethod({ GeomUtil.class })
public class AutoFeedCommand extends AutoallignThenShootCommand{
	
	public AutoFeedCommand() {
		super(() -> Rotation2d.kZero);
	}

	@Override
	public boolean shootReady() {
		boolean swerveReady = DriveConstants.inTolerance() || DriverStation.isAutonomous();
		double driveX = Drive.mInstance.getPose().getX();
		boolean unobstructed =  driveX < 3.2 || driveX > 4.8; // If we're outside the bump, we can shoot regardless of alignment
		return swerveReady && unobstructed;
	}

	// For time-based shooting to maintain consistent balls per second
	public double lastShootTime = 0;
	
}