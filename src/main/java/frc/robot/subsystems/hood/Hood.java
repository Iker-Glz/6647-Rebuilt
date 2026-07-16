package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Rotations;

import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.Mock.Logger;
import org.littletonrobotics.frc2026.launcher.LaunchCalculator;
import org.littletonrobotics.frc2026.launcher.LaunchCalculator.LaunchParameters;
import org.littletonrobotics.frc2026.launcher.LaunchCalculator.LaunchingParameters;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.bases.ServoMotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.robot.subsystems.shooter.Shooter;
import frc.lib.io.MotorIOTalonFX;

public class Hood extends ServoMotorSubsystem<MotorIOTalonFX> {

    public static final Setpoint IDLE = Setpoint.withCoastSetpoint();

    public static final Hood mInstance = new Hood();

    private Hood() {
        super(HoodConstants.getMotorIO(), "Hood", HoodConstants.kEpsilonThreshold);
		resetStartingPosition();
    }

     public void resetStartingPosition(){
		setCurrentPosition(Degrees.of(4.5));
	}

     @Override
     public void periodic() {
        super.periodic();
        // LaunchParameters launchParameters = LaunchCalculator.getInstance().calculate();//normal
        LaunchingParameters launchParams = LaunchCalculator.getInstance().getParameters();//shoot on the move
        if(Shooter.mInstance.getState()==Shooter.State.IDLE){
            applySetpoint(IDLE);
            SmartDashboard.putString("Hood/StringState", "IDLE");
        } else{
            applySetpoint(Setpoint.withMotionMagicSetpoint(launchParams.hoodAngle()));//Degrees.of(launchParams.hoodAngleDeg())
            SmartDashboard.putString("Hood/StringState", "INTERPOLATION");
        }
        SmartDashboard.putNumber("Hood/Interpolation (deg)", launchParams.hoodAngle().in(Degrees));
        Logger.recordOutput("Hood/Setpoint (deg)", getSetpointDoubleInUnits());
		Logger.recordOutput("Hood/Pos (deg)", getPosition().in(Degrees));
     }
    
}
