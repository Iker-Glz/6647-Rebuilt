package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Rotations;

import org.littletonrobotics.frc2026.FieldConstants;
import org.littletonrobotics.frc2026.Mock.Logger;
import org.littletonrobotics.frc2026.launcher.LaunchCalculator;
import org.littletonrobotics.frc2026.launcher.LaunchCalculator.LaunchParameters;
import org.littletonrobotics.frc2026.util.geometry.AllianceFlipUtil;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.bases.ServoMotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.io.MotorIOTalonFX;

public class Hood extends ServoMotorSubsystem<MotorIOTalonFX> {

    public static final Setpoint IDLE = Setpoint.withCoastSetpoint();

	public enum State {
		IDLE,
		SHOOTING,
		FIXED_POS
	}

    public State state = State.IDLE;
    public static final Hood mInstance = new Hood();

    private Hood() {
        super(HoodConstants.getMotorIO(), "Hood", HoodConstants.kEpsilonThreshold);
		resetStartingPosition();
    }

    public void setState(State state) {
		this.state = state;
	}

	public State getState() {
		return state;
	}

	public Command setStateCommand(State state) {
		return runOnce(() -> setState(state));
	}

     public void resetStartingPosition(){
		setCurrentPosition(Degrees.of(4.5));
	}

     @Override
     public void periodic() {
        super.periodic();
        LaunchParameters launchParams = LaunchCalculator.getInstance().calculate();
        switch (state) {
            case IDLE:
                // applySetpoint(IDLE);
                applySetpoint(Setpoint.withMotionMagicSetpoint(Degrees.of(launchParams.hoodAngleDeg())));
                break;
         
            case SHOOTING:
                applySetpoint(Setpoint.withMotionMagicSetpoint(Degrees.of(launchParams.hoodAngleDeg())));
                // regresiones hacer lunes
                // Angle targetAngle = LaunchCalculator.getInstance().getParameters().hoodAngle();
				// applySetpoint(Setpoint.withMotionMagicSetpoint(Degrees.of(Util.clamp(targetAngle.plus(Degrees.of(0.0)).in(Degrees), 5, 39))));
				break;
            case FIXED_POS:
                applySetpoint(Setpoint.withMotionMagicSetpoint(Degrees.of(20)));
            break;
        }
        SmartDashboard.putString("Hood/StringState", state.toString());
        Logger.recordOutput("Hood/Setpoint (deg)", getSetpointDoubleInUnits());
		Logger.recordOutput("Hood/Pos (deg)", getPosition().in(Degrees));
     }
    
}
