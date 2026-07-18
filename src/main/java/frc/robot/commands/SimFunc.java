package frc.robot.commands;

import org.littletonrobotics.frc2026.launcher.LaunchCalculator;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Robot;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.fuelSim.FuelSimConstants;

public class SimFunc {

    public static void shootSimFuel() {
        if (Robot.isReal()) return;
        if (Robot.fuelSim.getHeldBalls() <= 0) {
            return;
        }

        Pose2d robotPose = Drive.mInstance.getPose();

        Translation3d shooterPos = new Translation3d(
            robotPose.getX() + 0.3 * Math.cos(robotPose.getRotation().getRadians()),
            robotPose.getY() + 0.3 * Math.sin(robotPose.getRotation().getRadians()),
            0.6
        );

        LaunchCalculator.LaunchingParameters launchParams = LaunchCalculator.getInstance().getParameters();

        double shootVel = 0.0508/* radio rueda shooter en metros*/ * launchParams.flywheelSpeed().in(RadiansPerSecond);
        Robot.fuelSim.shoot(
            shooterPos,
            shootVel,
            launchParams.hoodAngle().in(Degrees),
            robotPose.getRotation().getRadians()+Math.PI
        );

        SmartDashboard.putNumber("FuelSim/HeldCount", Robot.fuelSim.getHeldBalls());
    }

    static void intakeSimFuel() {
        if (Robot.isReal()) return;
        if (Robot.fuelSim.getHeldBalls() >= FuelSimConstants.MAX_INTAKE_AMMOUNT) return;//storage lo cambio dspues xd
        
        Pose2d robotPose = Drive.mInstance.getPose();

        Translation2d intakePos = robotPose.getTranslation().plus(
            new Translation2d(0.4, robotPose.getRotation()) // tamano del intake variable
        );

        if (Robot.fuelSim.intake(intakePos, FuelSimConstants.INTAKE_RADIUS)) {
            SmartDashboard.putNumber("FuelSim/HeldCount", Robot.fuelSim.getHeldBalls());
        }
    }

    public static void exaustSimFuel() {
        if (Robot.isReal()) return;
        if (Robot.fuelSim.getHeldBalls() <= 0) {
            return;
        }

        Pose2d robotPose = Drive.mInstance.getPose();
        Translation3d convertedRobotPose = new Translation3d(robotPose.getX(), robotPose.getY(),0);

        Robot.fuelSim.exaust(
            convertedRobotPose,
            robotPose.getRotation().getRadians()
        );

        SmartDashboard.putNumber("FuelSim/HeldCount", Robot.fuelSim.getHeldBalls());
    }
    
}
