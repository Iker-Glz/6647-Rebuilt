package frc.robot.subsystems.ballSim;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;

public class BallSim {
    private Translation3d position = new Translation3d();
    private Translation3d velocity = new Translation3d();
    private boolean active = false;
    private int heldBalls = 0;

    private static final double GRAVITY = -9.8;
    private static final double DT = 0.02;

    public static final Translation2d[] FIELD_BALL_POSITIONS = buildAllPositions();
    private static final Map<Translation2d, Boolean> ballAvailability = new HashMap<>();

    static {
        for (Translation2d pos : FIELD_BALL_POSITIONS) {
            ballAvailability.put(pos, true);
        }
    }

    private static Translation2d[] buildAllPositions() {
        List<Translation2d> all = new ArrayList<>();
        all.addAll(buildBluePre());
        all.addAll(buildCenterBalls());
        return all.toArray(new Translation2d[0]);
    }


    private static List<Translation2d> buildBluePre() {
        List<Translation2d> list = new ArrayList<>();
        double startX = 70.00164687633514 / 1000.0;
        double endX   = 0.52719646692276;
        int    countX = 4;
        double startY = 6.344491958618164;
        double endY   = 5.571189880371094;
        int    countY = 6;
        double stepX  = (countX > 1) ? (endX - startX) / (countX - 1) : 0;
        double stepY  = (countY > 1) ? (endY - startY) / (countY - 1) : 0;

        for (int i = 0; i < countX; i++)
            for (int j = 0; j < countY; j++)
                list.add(new Translation2d(startX + i * stepX, startY + j * stepY));

        return list;
    }

    private static List<Translation2d> buildCenterBalls() {
        List<Translation2d> list = new ArrayList<>();
        // bolas en el centro
        double startX = 8.143432235717773; 
        double endX   = 8.443432235717773; 
        int    countX = 3;
        double stepX  = (countX > 1) ? (endX - startX) / (countX - 1) : 0;

        double startY = 1.5;
        double endY   = 6.5;
        int    countY = 9;
        double stepY  = (countY > 1) ? (endY - startY) / (countY - 1) : 0;

        for (int i = 0; i < countX; i++) {
            for (int j = 0; j < countY; j++) {
                list.add(new Translation2d(startX + i * stepX, startY + j * stepY));
            }
        }

        return list;
}


    public static boolean isBallAvailable(Translation2d pos) {
        return ballAvailability.getOrDefault(pos, false);
    }

    public static void collectBall(Translation2d pos) {
        ballAvailability.put(pos, false);
    }

    // reset bolas
    public static void resetFieldBalls() {
        for (Translation2d pos : FIELD_BALL_POSITIONS) {
            ballAvailability.put(pos, true);
        }
    }

    // para verlo en advantage scope
    private final StructArrayPublisher<Pose3d> ballPublisher =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("BallSim/ShotBall", Pose3d.struct)
            .publish();

    private final StructArrayPublisher<Pose3d> heldBallPublisher =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("BallSim/HeldBalls", Pose3d.struct)
            .publish();

    private final StructArrayPublisher<Pose3d> fieldBallPublisher =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("BallSim/FieldBalls", Pose3d.struct)
            .publish();

    // shoot o cielos hermano me acabo de darcuenta que todo es lista excepto el shoot 
    // por eso solo sale una disparada lo tendre que arreglar a ver si no se me olvida
    // y tambien hace que si esta en el goal salga por atras si algun alex lee esto recuerdeme
    // porque se mi olvida xd       en mi defenca no lo arreglo porque estoy de camino a tamaulipas
    // y me queda poca pila asi que solo acabo el segundo auto y ya quedo 
    public void shoot(Translation3d startPos, double speed, double verticalAngleDeg, double robotHeadingRad) {
        if (heldBalls <= 0) return;
        position = startPos;
        double vertAngle = Math.toRadians(verticalAngleDeg);
        double horizontalSpeed = speed * Math.cos(vertAngle);
        velocity = new Translation3d(
            horizontalSpeed * Math.cos(robotHeadingRad),
            horizontalSpeed * Math.sin(robotHeadingRad),
            speed * Math.sin(vertAngle)
        );
        active = true;
        heldBalls = Math.max(0, heldBalls - 1);
    }

    public void intake() { heldBalls++; }
    public int getHeldBalls() { return heldBalls; }

    public void update(Pose3d robotPose) {
        // fisica
        if (active) {
            position = position.plus(velocity.times(DT));
            velocity = new Translation3d(
                velocity.getX(),
                velocity.getY(),
                velocity.getZ() + GRAVITY * DT
            );
            if (position.getZ() < 0) active = false;
        }

        ballPublisher.set(active
            ? new Pose3d[]{ new Pose3d(position, new Rotation3d()) }
            : new Pose3d[]{});

        // bolas stackeables en el robot
        Pose3d[] held = new Pose3d[heldBalls];
        for (int i = 0; i < heldBalls; i++) {
            held[i] = new Pose3d(
                robotPose.getX(),
                robotPose.getY(),
                0.3 + (i * 0.12),
                new Rotation3d()
            );
        }
        heldBallPublisher.set(held);

        // bolas
        long available = ballAvailability.values().stream().filter(v -> v).count();
        Pose3d[] fieldBalls = new Pose3d[(int) available];
        int idx = 0;
        for (Translation2d pos : FIELD_BALL_POSITIONS) {
            if (ballAvailability.getOrDefault(pos, false)) {
                fieldBalls[idx++] = new Pose3d(pos.getX(), pos.getY(), 0.05, new Rotation3d());
            }
        }
        fieldBallPublisher.set(fieldBalls);
    }

    public void reset() {
        position   = new Translation3d();
        velocity   = new Translation3d();
        active     = false;
        heldBalls  = 0;
        resetFieldBalls();
    }

    public boolean isActive() { return active; }
}