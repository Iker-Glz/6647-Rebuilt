package frc.robot.subsystems.fuelSim;

import org.littletonrobotics.frc2026.FieldConstants;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;

public class FuelSimConstants {
    static boolean redPre        = true;
	static boolean bluePre       = true;
	static boolean centerBalls   = true;
    static boolean preloadedBalls = true;

    static AprilTagFieldLayout layout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    static double fieldLength = layout.getFieldLength();
    static double fieldWidth  = layout.getFieldWidth();

    

    // pisica ooooo
    public static final double GRAVITY = -9.8;
    public static final double DT = 0.02;
    public static final double FRICTION = 2.0; // cambiar es la friccion de la cancha xd
    public static final double BALL_RADIUS = 0.0748; // metros
    public static final double ROBOT_RADIUS = 0.47;// metros

    // hub
    public static final double HUB_X_MIN = Math.min(
        FieldConstants.Hub.nearLeftCorner.getX(), FieldConstants.Hub.farLeftCorner.getX());
    public static final double HUB_X_MAX = Math.max(
        FieldConstants.Hub.nearLeftCorner.getX(), FieldConstants.Hub.farLeftCorner.getX());

    public static final double OPP_HUB_X_MIN = Math.min(
        FieldConstants.Hub.oppNearLeftCorner.getX(), FieldConstants.Hub.oppFarLeftCorner.getX());
    public static final double OPP_HUB_X_MAX = Math.max(
        FieldConstants.Hub.oppNearLeftCorner.getX(), FieldConstants.Hub.oppFarLeftCorner.getX());

    public static final double HUB_Y_MIN =
        FieldConstants.fieldWidth / 2.0 - FieldConstants.Hub.innerWidth / 2.0;
    public static final double HUB_Y_MAX =
        FieldConstants.fieldWidth / 2.0 + FieldConstants.Hub.innerWidth / 2.0;

    public static final double HUB_EXIT_MARGIN = 0.2;// metros para que no quede pegada al hub
    
}
