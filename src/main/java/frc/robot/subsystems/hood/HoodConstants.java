package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.BaseUnits;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.bases.ServoMotorSubsystem.ServoHomingConfig;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.io.MotorIOTalonFXSim;
import frc.lib.sim.PivotSim;
import frc.lib.sim.PivotSim.PivotSimConstants;
import frc.lib.util.Util;
import frc.robot.Ports;
import frc.robot.Robot;
import frc.robot.RobotConstants;

public class HoodConstants {
	public static final double kGearing = (40.0/11.0) * (161.0/10.0);

	public static final Util.DistanceAngleConverter converter = new Util.DistanceAngleConverter(Inches.of(0.6));

	public static final Angle kEpsilonThreshold = Units.Degrees.of(6.0);

	public static TalonFXConfiguration getFXConfig() {
		TalonFXConfiguration config = new TalonFXConfiguration();
		config.Slot0.kP = 300.0;
		config.Slot0.kD = 0.0;//5
		config.Slot0.kS = 0;
		config.Slot0.kG = 0.0;
		config.Slot0.kV = 0.0;

		config.MotionMagic.MotionMagicCruiseVelocity = 15;

		config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
		config.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

		config.Voltage.PeakForwardVoltage = 12.0;
		config.Voltage.PeakReverseVoltage = -12.0;

		config.CurrentLimits.StatorCurrentLimitEnable = Robot.isReal();
		config.CurrentLimits.StatorCurrentLimit = 120.0;

		config.CurrentLimits.SupplyCurrentLimitEnable = true;
		config.CurrentLimits.SupplyCurrentLimit = 40.0;
		config.CurrentLimits.SupplyCurrentLowerLimit = 40.0;
		config.CurrentLimits.SupplyCurrentLowerTime = 0.1;

		config.Feedback.SensorToMechanismRatio = kGearing;
		//config.Feedback.FeedbackRemoteSensorID = Ports.INTAKE_CANCODER.id;
		config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;

		config.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
		config.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;

		config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = Degrees.of(16).in(Rotations);
		config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = Degrees.of(16).in(Rotations);
		//config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = kFullStowPosition.in(Units.Rotations);

		//config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = kDeployPosition.in(Units.Rotations);

		config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
		config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
		return config;
	}

	public static CANcoderConfiguration getCancoderConfig() {
		CANcoderConfiguration config = new CANcoderConfiguration();
		config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1;
		config.MagnetSensor.MagnetOffset =  -0.345947;
		config.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
		return config;
	}

	public static MotorIOTalonFXConfig getIOConfig() {
		MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
		config.mainConfig = getFXConfig();
		config.mainID = Ports.HOOD.id;
		config.mainBus = Ports.HOOD.bus;
		config.mainName = "HOOD";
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
		simConstants.mechanismMaxHardStop = Units.Degrees.of(6.0);
		simConstants.mechanismMinHardStop = Degrees.of(20.0);//xd
		simConstants.simGravity = false;
		simConstants.mechanismStartPos = Units.Degrees.of(20.0);//xd
		simConstants.armLength = Centimeters.of(25);

		return simConstants;
	}

	public static ServoHomingConfig getServoHomingConfig() {
		ServoHomingConfig config = new ServoHomingConfig();
		config.kHomePosition = Units.Degrees.of(20.0);//xd
		config.kHomingTimeout = Units.Seconds.of(0.2);
		config.kHomingVoltage = Units.Volts.of(-1.0);
		config.kSetHomedVelocity = Units.DegreesPerSecond.of(1.0);

		return config;
	}
}
