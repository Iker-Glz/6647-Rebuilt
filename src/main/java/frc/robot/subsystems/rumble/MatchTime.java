package frc.robot.subsystems.rumble;

import java.lang.reflect.Array;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public final class MatchTime {
    private MatchTime() {}

    public static Trigger teleopRemaining(double seconds) {
        return new Trigger(() -> DriverStation.isTeleopEnabled()
                && DriverStation.getMatchTime() > 0
                && DriverStation.getMatchTime() <= seconds);
    }

    public static Trigger teleopRemainingArray(double[] seconds) {
        return new Trigger(() -> {
            double remaining = DriverStation.getMatchTime();
            if (remaining <= 0) return false;
            for (double sec : seconds) {
                if (remaining <= sec) return true;
            }
            return false;
        });
    }

    public static Trigger autoRemaining(double seconds) {
        return new Trigger(() -> DriverStation.isAutonomousEnabled()
                && DriverStation.getMatchTime() > 0
                && DriverStation.getMatchTime() <= seconds);
    }
}
