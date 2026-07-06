package frc.robot.subsystems.ballSim;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.littletonrobotics.frc2026.FieldConstants;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;

public class BallSim {
    private static class ShotBall {
        Translation3d position;
        Translation3d velocity;
        boolean active = true;
        boolean passedHub = false;

        ShotBall(Translation3d position, Translation3d velocity) {
            this.position = position;
            this.velocity = velocity;
        }
    }

    private final List<ShotBall> shotBalls = new ArrayList<>();
    private int heldBalls = 0;

    private static final double GRAVITY = -9.8;
    private static final double DT = 0.02;

    // hub
    private static final double HUB_X_MIN = Math.min(
        FieldConstants.Hub.nearLeftCorner.getX(), FieldConstants.Hub.farLeftCorner.getX());
    private static final double HUB_X_MAX = Math.max(
        FieldConstants.Hub.nearLeftCorner.getX(), FieldConstants.Hub.farLeftCorner.getX());

    // hub del oponente puede que la quite
    private static final double OPP_HUB_X_MIN = Math.min(
        FieldConstants.Hub.oppNearLeftCorner.getX(), FieldConstants.Hub.oppFarLeftCorner.getX());
    private static final double OPP_HUB_X_MAX = Math.max(
        FieldConstants.Hub.oppNearLeftCorner.getX(), FieldConstants.Hub.oppFarLeftCorner.getX());

    private static final double HUB_Y_MIN =
        FieldConstants.fieldWidth / 2.0 - FieldConstants.Hub.innerWidth / 2.0;
    private static final double HUB_Y_MAX =
        FieldConstants.fieldWidth / 2.0 + FieldConstants.Hub.innerWidth / 2.0;
    private static final double HUB_Z_MIN = FieldConstants.Hub.innerHeight;
    private static final double HUB_Z_MAX = FieldConstants.Hub.height;

    private static final double HUB_EXIT_MARGIN = 0.10; // metros para que no quede pegada al hub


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
        ballAvailability.clear();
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

        double vertAngle = Math.toRadians(verticalAngleDeg);
        double horizontalSpeed = speed * Math.cos(vertAngle);
        Translation3d velocity = new Translation3d(
            horizontalSpeed * Math.cos(robotHeadingRad),
            horizontalSpeed * Math.sin(robotHeadingRad),
            speed * Math.sin(vertAngle)
        );

        shotBalls.add(new ShotBall(startPos, velocity));
        heldBalls = Math.max(0, heldBalls - 1);
    }

    public void intake() { heldBalls++; }
    public int getHeldBalls() { return heldBalls; }

    public void update(Pose3d robotPose) {
        // fisica para cada bola disparada
        for (ShotBall ball : shotBalls) {
            if (!ball.active) continue;

            ball.position = ball.position.plus(ball.velocity.times(DT));
            ball.velocity = new Translation3d(
                ball.velocity.getX(),
                ball.velocity.getY(),
                ball.velocity.getZ() + GRAVITY * DT
            );

            checkHubPassthrough(ball);

            if (ball.position.getZ() < 0) {
                ball.active = false;
                // para que no desaparezca cuando cae ahora se convierte en field ball
                Translation2d landedPos = new Translation2d(ball.position.getX(), ball.position.getY());
                ballAvailability.put(landedPos, true);
            }
        }

        // quitar las que ya cayeron para que la lista no crezca infinito
        shotBalls.removeIf(b -> !b.active);

        Pose3d[] shotPoses = new Pose3d[shotBalls.size()];
        for (int i = 0; i < shotBalls.size(); i++) {
            shotPoses[i] = new Pose3d(shotBalls.get(i).position, new Rotation3d());
        }
        ballPublisher.set(shotPoses);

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
        List<Translation2d> availablePositions = new ArrayList<>();
        for (Map.Entry<Translation2d, Boolean> entry : ballAvailability.entrySet()) {
            if (entry.getValue()) availablePositions.add(entry.getKey());
        }
        Pose3d[] fieldBalls = new Pose3d[availablePositions.size()];
        for (int i = 0; i < availablePositions.size(); i++) {
            Translation2d pos = availablePositions.get(i);
            fieldBalls[i] = new Pose3d(pos.getX(), pos.getY(), 0.05, new Rotation3d());
        }
        fieldBallPublisher.set(fieldBalls);
    }

    // checar si paso el hub y /tp
    private void checkHubPassthrough(ShotBall ball) {
        if (ball.passedHub) return;

        double y = ball.position.getY();
        if (y < HUB_Y_MIN || y > HUB_Y_MAX) return;

        double x = ball.position.getX();

        if (x >= HUB_X_MIN && x <= HUB_X_MAX) {
            teleportBehindHub(ball, HUB_X_MIN, HUB_X_MAX);
        } else if (x >= OPP_HUB_X_MIN && x <= OPP_HUB_X_MAX) {
            teleportBehindHub(ball, OPP_HUB_X_MIN, OPP_HUB_X_MAX);
        }
    }

    // el /tp de las bolas
    private void teleportBehindHub(ShotBall ball, double xMin, double xMax) {
        boolean movingPositiveX = ball.velocity.getX() >= 0;
        double exitX = movingPositiveX ? xMax + HUB_EXIT_MARGIN : xMin - HUB_EXIT_MARGIN;

        ball.position = new Translation3d(exitX, ball.position.getY(), ball.position.getZ());
        ball.velocity = new Translation3d(); // pierde toda su velocidad cae derechito
        ball.passedHub = true;
    }

    public static List<Translation2d> getAvailableBalls() {
        List<Translation2d> balls = new ArrayList<>();

        for (Map.Entry<Translation2d, Boolean> entry : ballAvailability.entrySet()) {
            if (entry.getValue()) {
                balls.add(entry.getKey());
            }
        }

        return balls;
    }

    public void reset() {
        shotBalls.clear();
        heldBalls = 0;
        resetFieldBalls();
    }

    public boolean isActive() {
        return !shotBalls.isEmpty();
    }
}