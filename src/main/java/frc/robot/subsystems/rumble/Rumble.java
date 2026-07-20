package frc.robot.subsystems.rumble;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Rumble extends SubsystemBase {

    private final GenericHID hid;

    public Rumble(GenericHID hid) {
        this.hid = hid;
        setDefaultCommand(run(() -> setRumble(0)));
    }
    
    private void setRumble(double intensity) {
        hid.setRumble(RumbleType.kBothRumble, intensity);
    }

    public Command rumble(double intensity, Time duration) {
        return startEnd(() -> setRumble(intensity), () -> setRumble(0))
                .withTimeout(duration.in(Units.Seconds));
    }

    public Command pulse(int count, double intensity, Time onTime, Time offTime) {
        Command out = Commands.none();
        for (int i = 0; i < count; i++) {
            out = out.andThen(rumble(intensity, onTime));
            if (i < count - 1) out = out.andThen(Commands.waitTime(offTime));
        }
        return out;
    }
}
