package frc.robot.subsystems.intakeDeploy;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import edu.wpi.first.math.system.plant.DCMotor;
import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Rotations;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import frc.lib.bases.ServoMotorSubsystem.ServoHomingConfig;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.io.MotorIOTalonFXSim;
import frc.lib.sim.PivotSim;
import frc.lib.sim.PivotSim.PivotSimConstants;
import frc.lib.util.Util;
import frc.robot.Ports;
import frc.robot.Robot;

public class IntakeDeployConstants {
    public static final double kGearing = 35/1.0;

	public static final Angle kdeployangle = Units.Degrees.of(245.0);//5
	public static final Angle kretractangle = Units.Degrees.of(380.0);//125
	public static final Angle kpulseangle = Units.Degrees.of(315.0);//50

	public static final Angle kEpsilonThreshold = Units.Degrees.of(15.0);

	public static TalonFXConfiguration getFXConfig() {
		TalonFXConfiguration config = new TalonFXConfiguration();
		config.Slot0.kP = 10.0;
		config.Slot0.kD = 0.5;
		config.Slot0.kS = 0.0;
		config.Slot0.kG = 0.0;

		config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;//Elevator_Static
		config.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        config.MotionMagic.MotionMagicCruiseVelocity = 0.2;
		config.MotionMagic.MotionMagicAcceleration = 0.3;

		config.Voltage.PeakForwardVoltage = 8.0;
		config.Voltage.PeakReverseVoltage = -8.0;

		config.CurrentLimits.StatorCurrentLimitEnable = Robot.isReal();
		config.CurrentLimits.StatorCurrentLimit = 40.0;

		config.CurrentLimits.SupplyCurrentLimitEnable = true;
		config.CurrentLimits.SupplyCurrentLimit = 40.0;
		config.CurrentLimits.SupplyCurrentLowerLimit = 40.0;
		config.CurrentLimits.SupplyCurrentLowerTime = 0.1;

        config.Feedback.SensorToMechanismRatio = 1.0;
        config.Feedback.FeedbackRemoteSensorID = Ports.INTAKE_CANCODER.id;
		config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;

		config.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
		config.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;

		// config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = Degrees.of(16).in(Rotations);
		// config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = Degrees.of(16).in(Rotations);

		config.MotorOutput.NeutralMode = NeutralModeValue.Brake;//Coast
		config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
		return config;
	}

	public static CANcoderConfiguration getCancoderConfig() {
		CANcoderConfiguration config = new CANcoderConfiguration();
		config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1;
		config.MagnetSensor.MagnetOffset =  0.036377;//-0.319336;//-0.603759765625;
		config.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
		return config;
	}

	public static MotorIOTalonFXConfig getIOConfig() {
		MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
		config.mainConfig = getFXConfig();
		config.mainID = Ports.INTAKE_DEPLOY.id;
		config.mainBus = Ports.INTAKE_DEPLOY.bus;
		config.mainName = "INTAKE_DEPLOY";
		config.time = Units.Seconds;
		config.unit = Units.Degree;
		return config;
	}

	public static MotorIOTalonFX getMotorIO() {
		if (Robot.isReal()) {
			return new MotorIOTalonFX(getIOConfig());
		} else {
			return new MotorIOTalonFXSim(getIOConfig(), new PivotSim(getSimConstants()));
		}
	}

	public static PivotSimConstants getSimConstants() {
		PivotSimConstants simConstants = new PivotSimConstants();
		simConstants.gearing = kGearing;
		simConstants.momentOfInertia = Units.KilogramSquareMeters.of(0.6046665376);
		simConstants.motor = DCMotor.getKrakenX60Foc(1);
		simConstants.mechanismMaxHardStop = kdeployangle;
		simConstants.mechanismMinHardStop = kretractangle;
		simConstants.simGravity = false;
		simConstants.mechanismStartPos = kretractangle;
		simConstants.armLength = Centimeters.of(25);

		return simConstants;
	}

    public static ServoHomingConfig getServoHomingConfig() {
		ServoHomingConfig config = new ServoHomingConfig();
		config.kHomePosition = kdeployangle;
		config.kHomingTimeout = Units.Seconds.of(0.2);
		config.kHomingVoltage = Units.Volts.of(-1.0);
		config.kSetHomedVelocity = Units.DegreesPerSecond.of(1.0);

		return config;
	}

	
}
