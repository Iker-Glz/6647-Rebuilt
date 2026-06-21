package frc.robot.subsystems.intake;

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
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.sim.RollerSim;
import frc.lib.sim.RollerSim.RollerSimConstants;
import frc.robot.Ports;
import frc.robot.Robot;
import frc.robot.RobotConstants;

public class IntakeConstants {
    private static final double kGearing = (1.0 / 1.0);

	public static final Setpoint kNeutral = Setpoint.withNeutralSetpoint();
	public static final Voltage kIntakeVoltage = Units.Volts.of(12.0);
	public static final Voltage kOuttakeVoltage = Units.Volts.of(-8.0);
	public static final Voltage kFuelingVoltage = Units.Volts.of(8.0);

	public static TalonFXConfiguration getFXConfig() {
		TalonFXConfiguration config = new TalonFXConfiguration();

		config.CurrentLimits.StatorCurrentLimitEnable = Robot.isReal();
		config.CurrentLimits.StatorCurrentLimit = 40.0;

		config.CurrentLimits.SupplyCurrentLimitEnable = Robot.isReal();
		config.CurrentLimits.SupplyCurrentLimit = 40.0;
		config.CurrentLimits.SupplyCurrentLowerLimit = 40.0;
		config.CurrentLimits.SupplyCurrentLowerTime = 0.1;

		config.Voltage.PeakForwardVoltage = 12.0;
		config.Voltage.PeakReverseVoltage = -12.0;

		config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
		config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

		return config;
	}

    public static MotorIOTalonFXConfig getIOConfig() {
        MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
        config.mainConfig = getFXConfig();
        config.time = Units.Minute;
        config.unit = Units.Rotations;
        config.mainID = Ports.FUEL_ROLLERS.id;
        config.mainBus = Ports.FUEL_ROLLERS.bus;
        config.mainName = "FUEL_ROLLERS";
        config.followerIDs = new int[] { Ports.FUEL_ROLLERSF.id};
        config.followerBuses = new String[] { Ports.FUEL_ROLLERSF.bus };
        config.followerOpposeMain = new MotorAlignmentValue[] { MotorAlignmentValue.Opposed };
        config.followerNames = new String[] {"FUEL_ROLLERSF"};
        return config;
    }


	public static MotorIOTalonFX getMotorIO() {
		if (Robot.isReal()) {
			return new MotorIOTalonFX(getIOConfig());
		} else {
			return new MotorIOTalonFXSim(getIOConfig(), new RollerSim(getSimConstants()));
		}
	}

	public static RollerSimConstants getSimConstants() {
		RollerSimConstants simConstants = new RollerSimConstants();

		simConstants.motor = new DCMotor(
				12, 4.05, 275, 1.4, edu.wpi.first.math.util.Units.rotationsPerMinuteToRadiansPerSecond(7530), 1);
		simConstants.momentOfInertia = 0.000000001;
		simConstants.gearing = 1;

		return simConstants;
	}
}
