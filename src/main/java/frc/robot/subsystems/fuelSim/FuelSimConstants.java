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
    public static final double BALL_RADIUS = 0.0748; // metros para colisiones consigo mismas
    public static final double ROBOT_RADIUS = 0.47;// metros tavez cambio la logica para que seaa un cuadrado enves de un circulo
    public static final double ROBOT_STRENGTH = 0.6;// fuersa de rebote robot
    public static final double WALL_BOUNCE = 0.35; // 0 no rebota 1 rebota mucho xd
    public static final double EXAUST_VEL = 10;// fuersa para sacar bolas

    // cant fuel
    public static final int X_DEPOT_AMMOUNT = 4;// 4
    public static final int Y_DEPOT_AMMOUNT = 6;// 6
    public static final int X_CENTER_AMMOUNT = 12;// 12 5
    public static final int Y_CENTER_AMMOUNT = 30;// 30 15

    public static final double MAX_INTAKE_AMMOUNT = 80;

    public static final double HUB_EXIT_MARGIN = 0.2;// metros para que no quede pegada al hub

    public static final double INTAKE_RADIUS = 0.6;//radio intake no me acuerdo en que unidad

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
    
}
