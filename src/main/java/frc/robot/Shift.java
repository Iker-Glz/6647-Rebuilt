package frc.robot;

import java.util.Optional;
import java.util.function.DoublePredicate;
import java.util.function.DoubleUnaryOperator;

import org.littletonrobotics.frc2026.Mock.LoggedTunableNumber;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.MatchType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.lib.util.TunableNumber;

// Encapsulate logic relating to 2026 REBUILT Shifts
public enum Shift {
    DISABLED("Disabled", t -> !DriverStation.isEnabled(), t -> -1, 0),
    AUTO("Auto", t -> DriverStation.isAutonomous(), t -> t, 20),
    TRANSITION("Transition", t -> t > 130, t -> t - 130, 10),
    SHIFT_1("Shift 1", t -> t > 105, t -> t - 105, 25),
    SHIFT_2("Shift 2", t -> t > 80, t -> t - 80, 25),
    SHIFT_3("Shift 3", t -> t > 55, t -> t - 55, 25),
    SHIFT_4("Shift 4", t -> t > 30, t -> t - 30, 25),
    END_GAME("End Game", t -> t >= 0, t -> t, 30),
    TESTING("Testing", t -> true, t -> -1, 0);

    private static final Shift[] values = values();
    private static final int size = values.length;
    private static final double BUFFER_SECONDS = 2.0;

    private final String niceName;
    private final DoublePredicate conditionFn;
    private final DoubleUnaryOperator timeLeftFn;
    private final double duration;

    public static boolean isPracticeMatch = false;

    private boolean getOptHubActive(){
        return SmartDashboard.getBoolean("Hub Active (Testing)", true);
    }

    private static boolean wonAutoBackup(){
        return SmartDashboard.getBoolean("Won Auto Default", true);
    }

    private Shift(String name, DoublePredicate condition, DoubleUnaryOperator timeLeft, double duration) {
        niceName = name;
        conditionFn = condition;
        timeLeftFn = timeLeft;
        this.duration = duration;
        SmartDashboard.putBoolean("Hub Active (Testing)", true);
        SmartDashboard.putBoolean("Won Auto Default", true);
        SmartDashboard.putBoolean("Won Auto", true);
    }

    public Shift next() {
        return values[(ordinal() + 1) % size];
    }

    public Shift previous() {
        return values[(ordinal() - 1 + size) % size];
    }

    @Override
    public String toString() {
        return niceName;
    }

    public static Shift lookup(double matchTime) {
        for (Shift shift : values) {
            if (shift.conditionFn.test(matchTime)) {
                return shift;
            }
        }
        assert false : "Failed to match time " + String.format("%1.1f", matchTime) + " to Shift";
        return Shift.DISABLED;
    }

    public double timeLeft(double matchTime) {
        return timeLeftFn.applyAsDouble(matchTime);
    }

    /** Duration of this shift in seconds. */
    public double getDuration() {
        return duration;
    }

    /**
     * Time remaining in this shift (regardless of active/inactive).
     * Returns the raw timeLeft value clamped to [0, duration].
     */
    public double getShiftTimeRemaining(double matchTime) {
        double tl = timeLeft(matchTime);
        if (tl < 0 || duration <= 0) return 0;
        return Math.min(tl, duration);
    }

    /**
     * Time remaining in this shift ONLY if the shift is active; returns 0 otherwise.
     */
    public double getShiftActiveTimeRemaining(double matchTime) {
        return isActive() ? getShiftTimeRemaining(matchTime) : 0;
    }

    /**
     * How far through the shift we are, from 0.0 (just started) to 1.0 (about to end).
     * Useful for filling an LED strip as the shift progresses.
     */
    public double getShiftRemainingPercent(double matchTime) {
        if (duration <= 0) return 0;
        double remaining = getShiftTimeRemaining(matchTime);
        return 1.0 - (remaining / duration); // 0 at start, 1 at end
    }

    /**
     * Same as getShiftRemainingPercent but returns 0 when the shift is inactive.
     */
    public double getShiftActiveRemainingPercent(double matchTime) {
        return isActive() ? getShiftRemainingPercent(matchTime) : 0;
    }

    /**
     * Whether the hub should be active, accounting for the 2-second buffer
     * before and after active shifts. Endgame gets a pre-buffer but no post-buffer.
     */
    public boolean isHubActive(double matchTime) {
        if (isActive()) return true;

        double tl = timeLeft(matchTime);

        // Pre-buffer: hub activates 2s before the next active shift starts
        if (!disabledNext() && next().isActive() && tl >= 0 && tl <= BUFFER_SECONDS) {
            return true;
        }

        // Post-buffer: hub stays on 2s after the previous active shift ended
        // Does not apply when entering endgame
        if (this != END_GAME && duration > 0 && previous().isActive() && tl >= duration - BUFFER_SECONDS) {
            return true;
        }

        return false;
    }

    /**
     * Whether an active shift has a post-buffer (2s after it ends).
     * No post-buffer for endgame or if the next shift is also active.
     */
    private boolean hasPostBuffer() {
        if (this == END_GAME) return false;
        if (disabledNext()) return false;
        return !next().isActive();
    }

    /**
     * The effective duration of this shift's hub animation including buffers.
     * Pre-buffer (+2s) is always included. Post-buffer (+2s) only if applicable.
     */
    public double getEffectiveDuration() {
        if (duration <= 0) return 0;
        return BUFFER_SECONDS + duration + (hasPostBuffer() ? BUFFER_SECONDS : 0);
    }

    /**
     * Percentage through the hub-active window (0.0 to 1.0), accounting for the
     * 2-second buffers. Returns 0 if the hub is not active at this time.
     */
    public double getHubPercent(double matchTime) {
        Shift currentShift = Shift.lookup(matchTime);

        if (!currentShift.isHubActive(matchTime)) return 0;

        Shift activeShift;
        double elapsed;

        if (currentShift.isActive()) {
            activeShift = currentShift;
            double timeIntoShift = activeShift.duration - activeShift.timeLeft(matchTime);
            elapsed = BUFFER_SECONDS + timeIntoShift;
        } else {
            double tl = currentShift.timeLeft(matchTime);

            if (!currentShift.disabledNext() && currentShift.next().isActive() && tl <= BUFFER_SECONDS) {
                // Pre-buffer: in last 2s of inactive shift before active shift
                activeShift = currentShift.next();
                elapsed = BUFFER_SECONDS - tl;
            } else {
                // Post-buffer: in first 2s of inactive shift after active shift
                activeShift = currentShift.previous();
                double timeIntoCurrentShift = currentShift.duration - tl;
                elapsed = BUFFER_SECONDS + activeShift.duration + timeIntoCurrentShift;
            }
        }

        double effectiveDuration = activeShift.getEffectiveDuration();
        if (effectiveDuration <= 0) return 0;
        return Math.min(1.0, elapsed / effectiveDuration);
    }

    public static Boolean wonAuto() {
        String gameData = DriverStation.getGameSpecificMessage();

        boolean result;
        if (gameData.isEmpty()) {
            result = wonAutoBackup();
        } else {
            boolean redInactiveFirst = false;
            switch (gameData.charAt(0)) {
                case 'R' -> redInactiveFirst = true;
                case 'B' -> redInactiveFirst = false;
                default -> { result = wonAutoBackup(); SmartDashboard.putBoolean("Won Auto", result); return result; }
            }
            result = RobotConstants.isRedAlliance ? redInactiveFirst : !redInactiveFirst;
        }

        SmartDashboard.putBoolean("Won Auto", result);
        return result;
    }

    public boolean isActive() {
        if (this == DISABLED) {
            return false;
        } else if (this == AUTO || this == TRANSITION || this == END_GAME) {
            return true;
        } else if (this == TESTING) {
            return getOptHubActive();
        }

        Boolean wonAuto = wonAuto();

        if ((wonAuto && (this == SHIFT_2 || this == SHIFT_4)) || (!wonAuto && (this == SHIFT_1 || this == SHIFT_3))) {
            return true;
        }
        return false;
    }

    public boolean disabledNext() {
        return (this == AUTO || this == END_GAME);
    }

    public boolean isNextActive() {
        return disabledNext() ? false : next().isActive();
    }

    public static void updateDashboard() {
        updateDashboard(DriverStation.getMatchTime());
    }

    public static void updateDashboard(double matchTime) {
        Shift shift = Shift.lookup(matchTime);
        SmartDashboard.putString("Dash/Shift", shift.toString());
        SmartDashboard.putNumber("Shift Time", shift.timeLeft(matchTime));
        SmartDashboard.putBoolean("Dash/Hub Active", shift.isHubActive(matchTime));

        // Dash/ entries
        SmartDashboard.putNumber("Dash/MatchTimer", matchTime);

        if (shift.isActive()) {
            // Find merged group boundaries (consecutive active shifts)
            Shift groupEnd = shift;
            double mergedTimeLeft = shift.timeLeft(matchTime);
            while (!groupEnd.disabledNext() && groupEnd.next().isActive()) {
                groupEnd = groupEnd.next();
                mergedTimeLeft += groupEnd.duration;
            }

            Shift groupStart = shift;
            while (groupStart.ordinal() > 0
                    && !groupStart.previous().disabledNext()
                    && groupStart.previous().isActive()) {
                groupStart = groupStart.previous();
            }

            boolean isMerged = (groupStart != groupEnd);
            String displayName = (isMerged && groupEnd == END_GAME)
                    ? "Endgame" : shift.toString();

            SmartDashboard.putNumber("Dash/ShiftTimer", mergedTimeLeft);
            SmartDashboard.putString("Dash/CurrentShift", displayName);
        } else {
            // Time until next active shift starts (negative)
            double timeUntilActive = shift.timeLeft(matchTime);
            SmartDashboard.putNumber("Dash/ShiftTimer", -timeUntilActive);
            SmartDashboard.putString("Dash/CurrentShift", shift.toString());
        }
    }

    public static boolean inGame(){
        return DriverStation.isFMSAttached() || isPracticeMatch;
    }
}