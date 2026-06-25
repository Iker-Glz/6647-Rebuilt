package frc.robot.subsystems.intake;

import org.littletonrobotics.frc2026.Mock.Logger;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.bases.MotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.io.MotorIOTalonFX;

public class Intake extends MotorSubsystem<MotorIOTalonFX> {
	public static final Intake mInstance = new Intake();

	public enum State {
		IDLE,
		INTAKING,
		OUTTAKING, 
        FUELING
	}

	private State state = State.IDLE;

	public Intake() {
		super(IntakeConstants.getMotorIO(), "Intake");//maybe lo ocupo poner como Fuel Rollers pero no se
		// 													no lo ocupaba cambiar al final 
		// 													deberia de borrar el comentario envez de hacer esto xd
	}

	public void setState(State state) {
		this.state = state;
	}

	public Command setStateCommand(State state) {
		return runOnce(() -> setState(state));
	}

	public State getState() {
		return state;
	}
    

	@Override
	public void periodic() {
		switch (state) {
			case IDLE:
				applySetpoint(Setpoint.withNeutralSetpoint());
				break;
			case INTAKING:
				applySetpoint(Setpoint.withVoltageSetpoint(IntakeConstants.kIntakeVoltage));
				break;
			case OUTTAKING:
				applySetpoint(Setpoint.withVoltageSetpoint(IntakeConstants.kOuttakeVoltage));
				break;
            case FUELING:
                applySetpoint(Setpoint.withVoltageSetpoint(IntakeConstants.kFuelingVoltage));
		}
		SmartDashboard.putString("Intake/StringState", state.toString());
		super.periodic();
	}
    @Override
    public void outputTelemetry(){
        Logger.recordOutput("Intake Voltage", name);
    }
}
