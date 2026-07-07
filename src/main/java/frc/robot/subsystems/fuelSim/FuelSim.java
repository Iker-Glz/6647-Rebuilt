package frc.robot.subsystems.fuelSim;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.frc2026.FieldConstants;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;

public class FuelSim {
    
    public enum BallState { FIELD, FLYING, HELD }
    
    public static class SimBall {
        public Translation3d position;
        public Translation3d velocity;
        public BallState state;
        public boolean passedHub;
        public Pose3d cachedPose; // para el lag xd

        public SimBall(Translation2d fieldPos) {
            this.position = new Translation3d(fieldPos.getX(), fieldPos.getY(), 0.05);
            this.velocity = Translation3d.kZero;
            this.state = BallState.FIELD;
            this.passedHub = false;
            this.cachedPose = new Pose3d(this.position, ZERO_ROT); //el cache
        }
    }
    
    private final List<SimBall> balls = new ArrayList<>();
    // para el lag xd
    private int heldCount = 0;
    private int flyingCount = 0;
    
    // para que no tenga lag xd pero solo en el sim no llama a nada de esto en el robot xd
    private static final Rotation3d ZERO_ROT = new Rotation3d();
    // un arrar para crear nuevos en cada proceso xd
    private Pose3d[] posesCache = new Pose3d[0];

    // pisica ooooo
    private static final double GRAVITY = -9.8;
    private static final double DT = 0.02;

    // hub
    private static final double HUB_X_MIN = Math.min(
        FieldConstants.Hub.nearLeftCorner.getX(), FieldConstants.Hub.farLeftCorner.getX());
    private static final double HUB_X_MAX = Math.max(
        FieldConstants.Hub.nearLeftCorner.getX(), FieldConstants.Hub.farLeftCorner.getX());

    private static final double OPP_HUB_X_MIN = Math.min(
        FieldConstants.Hub.oppNearLeftCorner.getX(), FieldConstants.Hub.oppFarLeftCorner.getX());
    private static final double OPP_HUB_X_MAX = Math.max(
        FieldConstants.Hub.oppNearLeftCorner.getX(), FieldConstants.Hub.oppFarLeftCorner.getX());

    private static final double HUB_Y_MIN =
        FieldConstants.fieldWidth / 2.0 - FieldConstants.Hub.innerWidth / 2.0;
    private static final double HUB_Y_MAX =
        FieldConstants.fieldWidth / 2.0 + FieldConstants.Hub.innerWidth / 2.0;

    private static final double HUB_EXIT_MARGIN = 0.10;// metros para que no quede pegada al hub

    // un struct array publisher mejor que antes :)
    private final StructArrayPublisher<Pose3d> ballPublisher =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("FuelSim/Balls", Pose3d.struct)
            .publish();
    

    private static Translation2d[] buildAllPositions() {
        List<Translation2d> all = new ArrayList<>();
        all.addAll(buildBluePre());
        all.addAll(buildCenterBalls());
        return all.toArray(new Translation2d[0]);
    }

    public void shoot(Translation3d startPos, double speed, double verticalAngleDeg, double robotHeadingRad) {
        SimBall ballToShoot = null;
        
        // si tenemos bolas para empesar sino pues no dispara xd
        for (SimBall ball : balls) {
            if (ball.state == BallState.HELD) {
                ballToShoot = ball;
                break;
            }
        }

        if (ballToShoot == null) return;

        double vertAngle = Math.toRadians(verticalAngleDeg);
        double horizontalSpeed = speed * Math.cos(vertAngle);
        Translation3d velocity = new Translation3d(
            horizontalSpeed * Math.cos(robotHeadingRad),
            horizontalSpeed * Math.sin(robotHeadingRad),
            speed * Math.sin(vertAngle)
        );

        ballToShoot.position = startPos;
        ballToShoot.velocity = velocity;
        ballToShoot.state = BallState.FLYING;
        ballToShoot.passedHub = false;
        ballToShoot.cachedPose = new Pose3d(startPos, ZERO_ROT); //para el lag xd
        
        heldCount--;
        flyingCount++;
    }

    public boolean tryIntake(Translation2d intakePos, double radius) {
        SimBall closestBall = null;
        double radiusSq = radius * radius; // para quitar el translation 2d lo hare manual para el lag xd
        double closestDist = Double.MAX_VALUE;

        // intakear la mas cercana
        for (SimBall ball : balls) {
            if (ball.state == BallState.FIELD) {
                double dx = intakePos.getX() - ball.position.getX();
                double dy = intakePos.getY() - ball.position.getY();
                double distSq = dx * dx + dy * dy;
                // aqui esta lo qu dije arriba xd

                if (distSq < radiusSq && distSq < closestDist) {
                    closestDist = distSq;
                    closestBall = ball;
                }
            }
        }

        if (closestBall != null) {
            closestBall.state = BallState.HELD;
            heldCount++;
            return true;
        }
        return false;
    }

    public int getHeldBalls() {
        return heldCount; // para el lag xd
    }

    public List<SimBall> getFieldBalls() {
        List<SimBall> fieldBalls = new ArrayList<>();
        for (SimBall ball : balls) {
            if (ball.state == BallState.FIELD) fieldBalls.add(ball);
        }
        return fieldBalls;
    }

    public void update(Pose3d robotPose) {
        for (SimBall ball : balls) {
            if (ball.state == BallState.FLYING) {
                updateFlyingBall(ball);
            }
        }

        publishBalls(robotPose);
    }

    public void reset() {
        balls.clear();
        for (Translation2d pos : buildAllPositions()) {
            balls.add(new SimBall(pos));
        }
        heldCount = 0;
        flyingCount = 0;
        posesCache = new Pose3d[0];
    }

    public boolean isActive() {
        return flyingCount > 0;
    }

    private void updateFlyingBall(SimBall ball) {//voy a meter mate para que el lag xd
        double vx = ball.velocity.getX();
        double vy = ball.velocity.getY();
        double vz = ball.velocity.getZ() + GRAVITY * DT;

        ball.position = new Translation3d(
            ball.position.getX() + vx * DT,
            ball.position.getY() + vy * DT,
            ball.position.getZ() + vz * DT
        );
        ball.velocity = new Translation3d(vx, vy, vz);

        checkHubPassthrough(ball);

        // If it hits the ground, transition back to FIELD
        if (ball.position.getZ() < 0) {
            ball.position = new Translation3d(ball.position.getX(), ball.position.getY(), 0.05);
            ball.velocity = Translation3d.kZero;
            ball.state = BallState.FIELD;
            ball.cachedPose = new Pose3d(ball.position, ZERO_ROT);
            flyingCount--;
        } else {
            ball.cachedPose = new Pose3d(ball.position, ZERO_ROT);
        }
    }

    private void checkHubPassthrough(SimBall ball) {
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

    private void teleportBehindHub(SimBall ball, double xMin, double xMax) {
        boolean movingPositiveX = ball.velocity.getX() >= 0;
        double exitX = movingPositiveX ? xMax + HUB_EXIT_MARGIN : xMin - HUB_EXIT_MARGIN;

        ball.position = new Translation3d(exitX, ball.position.getY(), ball.position.getZ());
        ball.velocity = new Translation3d(); // no velocidad se buegeaba antes xd nomas era tp y seguia
        ball.passedHub = true;
    }

    private void publishBalls(Pose3d robotPose) {
        if (posesCache.length != balls.size()) {//para el lag xd para que solo corra en ciertos casos
            posesCache = new Pose3d[balls.size()];
        }
        int heldIndex = 0;

        for (int i = 0; i < balls.size(); i++) {
            SimBall ball = balls.get(i);
            if (ball.state == BallState.HELD) {
                // solo las bolas arriba del robot van a tener el new pose3d porque luego mi laptop no aguanta
                posesCache[i] = new Pose3d(
                    robotPose.getX(),
                    robotPose.getY(),
                    0.3 + (heldIndex * 0.12),
                    ZERO_ROT
                );
                heldIndex++;
            } else {
                // las otras bolas usan su pose 3d pasado asi mejor :)
                posesCache[i] = ball.cachedPose;
            }
        }
        ballPublisher.set(posesCache);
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

        for (int i = 0; i < countX; i++) {
            for (int j = 0; j < countY; j++) {
                list.add(new Translation2d(startX + i * stepX, startY + j * stepY));
            }
        }
        return list;
    }

    private static List<Translation2d> buildCenterBalls() {
        List<Translation2d> list = new ArrayList<>();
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
}