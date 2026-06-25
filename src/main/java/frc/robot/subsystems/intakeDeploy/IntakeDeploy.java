package frc.robot.subsystems.intakeDeploy;


import static edu.wpi.first.units.Units.Degrees;

import java.lang.Thread.State;

import org.littletonrobotics.frc2026.Mock.Logger;

import com.ctre.phoenix6.hardware.CANcoder;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.bases.ServoMotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.io.MotorIOTalonFX;
import frc.robot.Ports;

public class IntakeDeploy extends ServoMotorSubsystem<MotorIOTalonFX>{
    public static final Setpoint DEPLOY = Setpoint.withMotionMagicSetpoint(IntakeDeployConstants.kdeployangle);
	public static final Setpoint RETRACTED = Setpoint.withMotionMagicSetpoint(IntakeDeployConstants.kretractangle);
	public static final Setpoint IDLE = Setpoint.withCoastSetpoint();

	public static IntakeDeploy mInstance = new IntakeDeploy();
	public static IntakeDeploy getInstance() {
		return mInstance;
	}
	private final CANcoder intakeDeployCANcoder;
    public IntakeDeploy() {
		super(
				IntakeDeployConstants.getMotorIO(),
				"Intake Deploy",
				IntakeDeployConstants.kEpsilonThreshold);
		intakeDeployCANcoder = new CANcoder(Ports.INTAKE_CANCODER.id,Ports.INTAKE_DEPLOY.bus);
		intakeDeployCANcoder.getConfigurator().apply(IntakeDeployConstants.getCancoderConfig());
	}
	

	public void resetStartingPosition(){
		setCurrentPosition(Degrees.of(4.5));
	}


	@Override
	public void periodic(){
		super.periodic();  
	}

    @Override
	public void outputTelemetry() {
		Logger.recordOutput("Intake Deploy/Pos", getPosition().in(Degrees));
		super.outputTelemetry();
	}
    public Command deployCommand(){
		SmartDashboard.putString("IntakeDeploy/StringState", "DEPLOY");
		return setpointCommandWithWait(DEPLOY).andThen(setpointCommand(IDLE));
	}
    public Command retractCommand(){
		SmartDashboard.putString("IntakeDeploy/StringState", "RETRACTED");
		return setpointCommandWithWait(RETRACTED).andThen(setpointCommand(IDLE));
	}
	public Command pulseCommand() {
		SmartDashboard.putString("IntakeDeploy/StringState", "PULSING");
		return new Command() {
			private Timer timer = new Timer();
			private boolean deployPhase = true;

			@Override
			public void initialize() {
				addRequirements(IntakeDeploy.this);
				timer.restart();
				applySetpoint(DEPLOY);
				deployPhase = true;
			}

			@Override
			public void execute() {
				if (deployPhase && timer.hasElapsed(1.5)) {
					applySetpoint(RETRACTED);
					deployPhase = false;
					timer.restart();
				} else if (!deployPhase && timer.hasElapsed(1.5)) {
					applySetpoint(DEPLOY);
					deployPhase = true;
					timer.restart();
				}
			}

			@Override
			public void end(boolean interrupted) {
				applySetpoint(DEPLOY);
			}
		};
	}
}