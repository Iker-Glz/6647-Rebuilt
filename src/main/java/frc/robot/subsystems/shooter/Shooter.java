package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.frc2026.launcher.LaunchCalculator;
import org.littletonrobotics.frc2026.launcher.LaunchCalculator.LaunchParameters;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.lib.bases.FlywheelMotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.robot.subsystems.hood.Hood;
import frc.lib.io.MotorIOTalonFX;

public class Shooter extends FlywheelMotorSubsystem<MotorIOTalonFX> {
    public static final Setpoint IDLE = Setpoint.withCoastSetpoint();

    public static final Shooter mInstance = new Shooter();

    private Shooter() {
        super(ShooterConstants.getMotorIO(), "4xShooter", RadiansPerSecond.of(5.5));
    }

     @Override
     public void periodic() {
        super.periodic();
        LaunchParameters launchParams = LaunchCalculator.getInstance().calculate();
        //Regresiones hacer lunes mas tarde veo si meto flywheel y shotocalculator
        if(Hood.mInstance.getState()==Hood.State.IDLE){
            SmartDashboard.putString("4xShooter/StringState", "IDLE");
            applySetpoint(IDLE);
        }else{
            SmartDashboard.putString("4xShooter/StringState", "INTERPOLATION");
            applySetpoint(Setpoint.withVelocitySetpoint(RadiansPerSecond.of(200)));
            // applySetpoint(Setpoint.withVelocitySetpoint(RadiansPerSecond.of(launchParams.flywheelSpeedRadS())));
        }
        SmartDashboard.putNumber("4xShooter/Velocity Rotations Per Second", getVelocity().in(RadiansPerSecond));
		SmartDashboard.putNumber("4xShooter/Setpoint Rotations Per Second", RotationsPerSecond.fromBaseUnits(getSetpoint().baseUnits));
        SmartDashboard.putString("4xShooter/Current State", (Hood.mInstance.getState()==Hood.State.IDLE)?"IDLE":"ACTIVE");

     }
     
    
}
