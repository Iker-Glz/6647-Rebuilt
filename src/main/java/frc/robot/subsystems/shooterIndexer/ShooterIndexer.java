package frc.robot.subsystems.shooterIndexer;

import static edu.wpi.first.units.Units.Percent;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import frc.lib.bases.MotorSubsystem;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.io.MotorIOTalonFX;

public class ShooterIndexer extends MotorSubsystem<MotorIOTalonFX> {
    public static final Setpoint IDLE = Setpoint.withNeutralSetpoint();
    public static final Setpoint SHOOTING = Setpoint.withVoltageSetpoint(Voltage.ofBaseUnits(9, Volts));
    public static final Setpoint EXAUSTING = Setpoint.withDutyCycleSetpoint(Percent.of(-5));


    public static final ShooterIndexer mInstance = new ShooterIndexer();
    
    private ShooterIndexer(){
        super(ShooterIndexerConstants.getMotorIO(), "Shooter Indexer");
    }

    @Override
    public void periodic(){
        super.periodic();
    }
}
