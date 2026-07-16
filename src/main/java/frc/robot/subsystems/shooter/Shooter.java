package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.frc2026.launcher.LaunchCalculator;
import org.littletonrobotics.frc2026.launcher.LaunchCalculator.LaunchParameters;
import org.littletonrobotics.frc2026.launcher.LaunchCalculator.LaunchingParameters;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.bases.FlywheelMotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.robot.subsystems.hood.Hood;
import frc.lib.io.MotorIOTalonFX;

public class Shooter extends FlywheelMotorSubsystem<MotorIOTalonFX> {
    public static final Setpoint IDLE = Setpoint.withCoastSetpoint();

    public enum State{
        IDLE,
        SHOOTING
    }
    public State state = State.IDLE;
    public static final Shooter mInstance = new Shooter();

    private Shooter() {
        super(ShooterConstants.getMotorIO(), "4xShooter", RadiansPerSecond.of(5.5));
    }

    public void setState(State state){
        this.state = state;
    }

    public State getState(){
        return state;
    }

    public Command setStateCommand(State state){
        return runOnce(() -> setState(state));
    }

     @Override
     public void periodic() {
        super.periodic();
        // LaunchParameters launchParameters = LaunchCalculator.getInstance().calculate();//normal
        LaunchingParameters launchParams = LaunchCalculator.getInstance().getParameters();//shoot on the move
        switch(state){
            case IDLE:
                applySetpoint(IDLE);
                break;
            case SHOOTING:
                // applySetpoint(Setpoint.withVelocitySetpoint(RadiansPerSecond.of(200)));//para probar
                applySetpoint(Setpoint.withVelocitySetpoint(launchParams.flywheelSpeed()));//RadiansPerSecond.of(launchParameters.flywheelSpeedRadS())normal
        }
        SmartDashboard.putNumber("4xShooter/Interpolation (rads/s)", launchParams.flywheelSpeed().in(RadiansPerSecond));
        SmartDashboard.putNumber("4xShooter/Velocity Rotations Per Second", getVelocity().in(RadiansPerSecond));
		SmartDashboard.putNumber("4xShooter/Setpoint Rotations Per Second", RotationsPerSecond.fromBaseUnits(getSetpoint().baseUnits));
        SmartDashboard.putString("4xShooter/Current State", (Shooter.mInstance.getState()==Shooter.State.IDLE)?"IDLE":"ACTIVE");

     }
     
    
}
