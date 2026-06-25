package frc.robot.subsystems.indexerTubes;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.bases.MotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.io.MotorIOTalonFX;

public class IndexerTubes extends MotorSubsystem<MotorIOTalonFX> {
	public static final IndexerTubes mInstance = new IndexerTubes();
	public enum State {
		IDLE,
		FUELING,
		OUTTAKING
	}

	private State state = State.IDLE;

	public IndexerTubes() {
		super(IndexerTubesConstants.getMotorIO(), "Indexer Tubes");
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
			case FUELING:
				applySetpoint(Setpoint.withVoltageSetpoint(IndexerTubesConstants.kIntakeVoltage));
				break;
			case OUTTAKING:
				applySetpoint(Setpoint.withVoltageSetpoint(IndexerTubesConstants.kOuttakeVoltage));
				break;
		}
		SmartDashboard.putString("IndexerTubes/StringState", state.toString());
		super.periodic();
	}
}
