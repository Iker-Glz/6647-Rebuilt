package frc.robot.subsystems.fuelSim;

import java.util.ArrayList;
import java.util.List;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;
import org.littletonrobotics.frc2026.FieldConstants;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class FuelSim {
    
    public enum BallState {
        FIELD, 
        ROLLING,
        FLYING, 
        HELD 
    }
    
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

    // un struct array publisher mejor que antes :)
    private final StructArrayPublisher<Pose3d> ballPublisher =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("FuelSim/Balls", Pose3d.struct)
            .publish();
        

    private static Translation2d[] buildAllPositions() {
        List<Translation2d> all = new ArrayList<>();
        if(FuelSimConstants.bluePre) all.addAll(buildBluePre());
        if(FuelSimConstants.redPre) all.addAll(buildRedPre());
        if(FuelSimConstants.centerBalls) all.addAll(buildCenterBalls());
        return all.toArray(new Translation2d[0]);
    }

    public void shoot(Translation3d startPos, double speed, double verticalAngleDeg, double robotHeadingRad) {
        SimBall ballToShoot = null;
        
        for (SimBall ball : balls) {
            if (ball.state == BallState.HELD) {
                ballToShoot = ball;
                break;
            }
        }

        // si tenemos bolas para empesar sino pues no dispara xd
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

    public boolean intake(Translation2d intakePos, double radius) {
        SimBall closestBall = null;
        double radiusSq = radius * radius; // para quitar el translation 2d lo hare manual para el lag xd
        double closestDist = Double.MAX_VALUE;

        // intakear la mas cercana
        for (SimBall ball : balls) {
            if (ball.state == BallState.FIELD || ball.state == BallState.ROLLING) {//para que tambier agarre las qu estan rodando xd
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

    public void exaust(Translation3d startPos, double robotHeadingRad) {
        SimBall ballToExaust = null;
        
        for (SimBall ball : balls) {
            if (ball.state == BallState.HELD) {
                ballToExaust = ball;
                break;
            }
        }

        // si tenemos bolas para empesar sino pues no dispara xd
        if (ballToExaust == null) return;

        double horizontalSpeed = FuelSimConstants.EXAUST_VEL;
        Translation3d velocity = new Translation3d(
            horizontalSpeed * Math.cos(robotHeadingRad),
            horizontalSpeed * Math.sin(robotHeadingRad),
            0
        );

        ballToExaust.position = startPos;
        ballToExaust.velocity = velocity;
        ballToExaust.state = BallState.ROLLING;
        ballToExaust.passedHub = false;
        ballToExaust.cachedPose = new Pose3d(startPos, ZERO_ROT); //para el lag xd
        
        heldCount--;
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

    public void update(Pose3d robotPose, Translation2d robotVelocity) {
        for (SimBall ball : balls) {
            switch (ball.state) {//para no un if else if else xd
                case FLYING -> updateFlyingBall(ball);
                case ROLLING -> updateRollingBall(ball);
                default -> {}
            }
            if (ball.state != BallState.HELD && ball.state != BallState.FLYING) {
                resolveRobotCollision(ball, robotPose, robotVelocity);
                resolveWallCollision(ball);
            }
        }
        for (int i = 0; i < balls.size(); i++) {
            for (int j = i + 1; j < balls.size(); j++) {
                resolveBallCollision(balls.get(i), balls.get(j));
            }
        }
        publishBalls(robotPose);
        SmartDashboard.putNumber("FuelSim/flyingCount", flyingCount);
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
        double vz = ball.velocity.getZ() + FuelSimConstants.GRAVITY * FuelSimConstants.DT;

        ball.position = new Translation3d(
            ball.position.getX() + vx * FuelSimConstants.DT,
            ball.position.getY() + vy * FuelSimConstants.DT,
            ball.position.getZ() + vz * FuelSimConstants.DT
        );
        ball.velocity = new Translation3d(vx, vy, vz);

        checkHubPassthrough(ball);

        // si toca el piso se pone a rodar xd
        if (ball.position.getZ() < 0) {
            ball.position = new Translation3d(ball.position.getX(), ball.position.getY(), 0.05);
            ball.velocity = new Translation3d(vx, vy, 0);
            ball.state = BallState.ROLLING;
            ball.cachedPose = new Pose3d(ball.position, ZERO_ROT);
            flyingCount--;
        } else {
            ball.cachedPose = new Pose3d(ball.position, ZERO_ROT);
        }
    }

    private void checkHubPassthrough(SimBall ball) {
        if (ball.passedHub) return;

        double y = ball.position.getY();
        if (y < FuelSimConstants.HUB_Y_MIN || y > FuelSimConstants.HUB_Y_MAX) return;

        double x = ball.position.getX();

        if (x >= FuelSimConstants.HUB_X_MIN && x <= FuelSimConstants.HUB_X_MAX) {
            tpBehindHub(ball, FuelSimConstants.HUB_X_MIN, FuelSimConstants.HUB_X_MAX);
        } else if (x >= FuelSimConstants.OPP_HUB_X_MIN && x <= FuelSimConstants.OPP_HUB_X_MAX) {
            tpBehindHub(ball, FuelSimConstants.OPP_HUB_X_MIN, FuelSimConstants.OPP_HUB_X_MAX);
        }
    }

    private void tpBehindHub(SimBall ball, double xMin, double xMax) {
        boolean movingPositiveX = ball.velocity.getX() >= 0;
        double exitX = movingPositiveX ? xMax + FuelSimConstants.HUB_EXIT_MARGIN : xMin - FuelSimConstants.HUB_EXIT_MARGIN;

        // 0.7 la altura de donde sale el hub xd
        ball.position = new Translation3d(exitX, ball.position.getY(), 0.7);

        //calcular vel en y para que salga del hub xd
        double exitSpeed = 2.5;
        double exitXVel = movingPositiveX ? exitSpeed : -exitSpeed;
        double exitYVel = (2.5 - (0.625 * ball.position.getY()));

        ball.velocity = new Translation3d(exitXVel, exitYVel, -1.2);
        ball.passedHub = true;
    }

    private void updateRollingBall(SimBall ball) {
        double dt = FuelSimConstants.DT;
        double friction = FuelSimConstants.FRICTION;

        double vx = ball.velocity.getX();
        double vy = ball.velocity.getY();

        double speed = Math.hypot(vx, vy);

        if (speed < 0.05) {
            ball.velocity = Translation3d.kZero;
            ball.state = BallState.FIELD;
            ball.cachedPose = new Pose3d(ball.position, ZERO_ROT);
            return;
        }

        // le ponemos friccion para que se detenga xd solo dajarle a la vel
        double newSpeed = Math.max(0, speed - friction * dt);
        double scale = newSpeed / speed;

        vx *= scale;
        vy *= scale;

        ball.velocity = new Translation3d(vx, vy, 0);

        ball.position = new Translation3d(
            ball.position.getX() + vx * dt,
            ball.position.getY() + vy * dt,
            0.05
        );

        ball.cachedPose = new Pose3d(ball.position, ZERO_ROT);
    }

    private void resolveBallCollision(SimBall ballA, SimBall ballB) {
        if (ballA.state == BallState.HELD || ballB.state == BallState.HELD)
            return;
        final double radius = FuelSimConstants.BALL_RADIUS;
        final double minDist = radius * 2.0;

        double dx = ballB.position.getX() - ballA.position.getX();
        double dy = ballB.position.getY() - ballA.position.getY();

        double distSq = dx * dx + dy * dy;

        if (distSq >= minDist * minDist)
            return;
        
        double dist = Math.sqrt(Math.max(distSq, 1e-9));

        double nx = dx / dist;//collision normal
        double ny = dy / dist;

        //para que no se superpongan xd
        double overlap = minDist - dist;
        double correction = overlap * 0.5;

        ballA.position = new Translation3d(
            ballA.position.getX() - nx * correction,
            ballA.position.getY() - ny * correction,
            ballA.position.getZ());

        ballB.position = new Translation3d(
            ballB.position.getX() + nx * correction,
            ballB.position.getY() + ny * correction,
            ballB.position.getZ());

        //velocidad relativa
        double rvx = ballA.velocity.getX() - ballB.velocity.getX();
        double rvy = ballA.velocity.getY() - ballB.velocity.getY();

        double velAlongNormal = rvx * nx + rvy * ny;

        if (velAlongNormal > 0)//ya se separaron
            return;

        // Collision
        double restitution = 0.75;
        double impulse = -(1.0 + restitution) * velAlongNormal * 0.5;

        double ix = impulse * nx;
        double iy = impulse * ny;

        ballA.velocity = new Translation3d(
            ballA.velocity.getX() + ix,
            ballA.velocity.getY() + iy,
            ballA.velocity.getZ());
        ballB.velocity = new Translation3d(
            ballB.velocity.getX() - ix,
            ballB.velocity.getY() - iy,
            ballB.velocity.getZ());

        ballA.cachedPose = new Pose3d(ballA.position, ZERO_ROT);
        ballB.cachedPose = new Pose3d(ballB.position, ZERO_ROT);
    }

    private void resolveRobotCollision(
            SimBall ball,
            Pose3d robotPose,
            Translation2d robotVelocity) {

        double dx = ball.position.getX() - robotPose.getX();
        double dy = ball.position.getY() - robotPose.getY();

        double dist = Math.hypot(dx, dy);
        double minDist =
            FuelSimConstants.ROBOT_RADIUS +
            FuelSimConstants.BALL_RADIUS;

        if (dist >= minDist)
            return;

        double nx = dx / Math.max(dist, 1e-9);
        double ny = dy / Math.max(dist, 1e-9);

        double overlap = minDist - dist;

        ball.position = new Translation3d(
            ball.position.getX() + nx * overlap,
            ball.position.getZ());
            ball.position.getY() + ny * overlap,

        // robot transfiere velocidad a la bola xd
        double pushStrength = FuelSimConstants.ROBOT_STRENGTH;

        ball.velocity = new Translation3d(
            robotVelocity.getX() + nx * pushStrength,
            robotVelocity.getY() + ny * pushStrength,
            0
        );

        if (ball.state == BallState.FIELD)
            ball.state = BallState.ROLLING;
    }
    private void resolveWallCollision(SimBall ball) {
        double x = ball.position.getX();
        double y = ball.position.getY();

        double vx = ball.velocity.getX();
        double vy = ball.velocity.getY();

        double r = FuelSimConstants.BALL_RADIUS;
        double restitution = FuelSimConstants.WALL_BOUNCE;

        // Left wall
        if (x < r) {
            x = r;
            vx = -vx * restitution;
        }
        // Right wall
        if (x > FieldConstants.fieldLength - r) {
            x = FieldConstants.fieldLength - r;
            vx = -vx * restitution;
        }
        // Bottom wall
        if (y < r) {
            y = r;
            vy = -vy * restitution;
        }
        // Top wall
        if (y > FieldConstants.fieldWidth - r) {
            y = FieldConstants.fieldWidth - r;
            vy = -vy * restitution;
        }

        ball.position = new Translation3d(x, y, ball.position.getZ());
        ball.velocity = new Translation3d(vx, vy, ball.velocity.getZ());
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

    public static List<Translation2d> buildBluePre() {
        List<Translation2d> list = new ArrayList<>();
        double startX = 70.00164687633514 / 1000.0;
        double endX   = 0.52719646692276;
        int    countX = FuelSimConstants.X_DEPOT_AMMOUNT;
        double startY = 6.344491958618164;
        double endY   = 5.571189880371094;
        int    countY = FuelSimConstants.Y_DEPOT_AMMOUNT;
        double stepX  = (countX > 1) ? (endX - startX) / (countX - 1) : 0;
        double stepY  = (countY > 1) ? (endY - startY) / (countY - 1) : 0;

        for (int i = 0; i < countX; i++) {
            for (int j = 0; j < countY; j++) {
                list.add(new Translation2d(startX + i * stepX, startY + j * stepY));
            }
        }
        return list;
    }
    
    public static List<Translation2d> buildRedPre() {
        List<Translation2d> list = new ArrayList<>();
        double startX = 0.52719646692276;
        double endX   = 70.00164687633514 / 1000.0;
        int    countX = FuelSimConstants.X_DEPOT_AMMOUNT;
        double startY = 5.571189880371094;
        double endY   = 6.344491958618164;
        int    countY = FuelSimConstants.Y_DEPOT_AMMOUNT;
        double stepX  = (countX > 1) ? (endX - startX) / (countX - 1) : 0;
        double stepY  = (countY > 1) ? (endY - startY) / (countY - 1) : 0;

        for (int i = 0; i < countX; i++) {
            for (int j = 0; j < countY; j++) {
                double blueX = startX + i * stepX;
                double blueY = startY + j * stepY;
                list.add(new Translation2d(FuelSimConstants.fieldLength - blueX, FuelSimConstants.fieldWidth - blueY));
            }
        }
        System.out.println("Red Pre Balls: " + list);
        return list;
    }

    public static List<Translation2d> buildCenterBalls() {
        List<Translation2d> list = new ArrayList<>();
        double startX = 7.5;
        double endX   = 9;
        int    countX = FuelSimConstants.X_CENTER_AMMOUNT;
        double stepX  = (countX > 1) ? (endX - startX) / (countX - 1) : 0;

        double startY = 1.5;
        double endY   = 6.5;
        int    countY = FuelSimConstants.Y_CENTER_AMMOUNT;
        double stepY  = (countY > 1) ? (endY - startY) / (countY - 1) : 0;

        for (int i = 0; i < countX; i++) {
            for (int j = 0; j < countY; j++) {
                list.add(new Translation2d(startX + i * stepX, startY + j * stepY));
            }
        }
        return list;
    }
}