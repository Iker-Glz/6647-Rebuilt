package frc.robot.subsystems.shooterIndexer;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Voltage;
import frc.lib.io.MotorIOTalonFX;
import frc.lib.io.MotorIOTalonFX.MotorIOTalonFXConfig;
import frc.lib.io.MotorIOTalonFXSim;
import frc.lib.sim.RollerSim;
import frc.lib.sim.RollerSim.RollerSimConstants;
import frc.robot.Ports;
import frc.robot.Robot;

public class ShooterIndexerConstants {

	public static final Voltage kIntakeVoltage = Units.Volts.of(6.0);
	public static final Voltage kShootingVoltage = Units.Volts.of(-6.0);
	public static final double kGearing = 47.0 / 18.0;
	public static final double kWheelDiameterMeters = 0.076;

	/** Ratio to convert shooter wheel velocity to indexer wheel velocity for surface speed matching. */
	public static final double kVelocityRatio = 0.111/*temporary value change for later in shooter Constants kWheelDiameterMeters*/ / kWheelDiameterMeters;

	public static TalonFXConfiguration getFXConfig() {
		TalonFXConfiguration FXConfig = new TalonFXConfiguration();

		FXConfig.CurrentLimits.StatorCurrentLimitEnable = Robot.isReal();
		FXConfig.CurrentLimits.StatorCurrentLimit = 60.0;

		FXConfig.CurrentLimits.SupplyCurrentLimitEnable = Robot.isReal();
		FXConfig.CurrentLimits.SupplyCurrentLimit = 40.0;
		FXConfig.CurrentLimits.SupplyCurrentLowerLimit = 40.0;
		FXConfig.CurrentLimits.SupplyCurrentLowerTime = 0.1;

		FXConfig.Voltage.PeakForwardVoltage = 12.0;
		FXConfig.Voltage.PeakReverseVoltage = -12.0;

		FXConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

		FXConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
		FXConfig.Feedback.SensorToMechanismRatio = kGearing;

		return FXConfig;
	}

	public static MotorIOTalonFXConfig getIOConfig() {
		MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
		config.mainConfig = getFXConfig();
		config.mainID = Ports.SHOOTER_INDEXLEFT.id;
		config.mainBus = Ports.SHOOTER_INDEXLEFT.bus;
		config.mainName = "SHOOTER_INDEXLEFT";
		config.time = Units.Second;
		config.unit = Units.Degree;
		config.followerIDs = new int[] { Ports.SHOOTER_INDEXRIGHTF.id };
        config.followerBuses = new String[] { Ports.SHOOTER_INDEXRIGHTF.bus };
        config.followerOpposeMain = new MotorAlignmentValue[] { MotorAlignmentValue.Opposed };
		config.followerNames = new String[] {"SHOOTER_INDEXRIGHTF"};
		return config;
	}

	public static RollerSimConstants getSimConstants() {
		RollerSimConstants simConstants = new RollerSimConstants();

		simConstants.gearing = kGearing;
		simConstants.motor = DCMotor.getKrakenX60Foc(1);
		simConstants.momentOfInertia = 0.0000002;

		return simConstants;
	}

	public static MotorIOTalonFX getMotorIO() {
		if (Robot.isReal()) {
			return new MotorIOTalonFX(getIOConfig());
		} else {
			return new MotorIOTalonFXSim(getIOConfig(), new RollerSim(getSimConstants()));
		}
	}
}
