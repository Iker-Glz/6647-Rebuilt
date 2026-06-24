package frc.robot.commands;

import java.util.function.Supplier;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.subsystems.drive.DriveConstants;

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
    public void execute() {
        super.execute(); 
    }

    @Override
    public void end(boolean interrupted) {
        super.end(interrupted); 
        DriveConstants.pointToPointActive = false; 
    }
}