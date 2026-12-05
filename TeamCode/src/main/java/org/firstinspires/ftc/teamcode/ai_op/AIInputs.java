package org.firstinspires.ftc.teamcode.ai_op;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.AI.RobotSnapshot;
import org.firstinspires.ftc.teamcode.subsystems.ElementQueueSub;
import org.firstinspires.ftc.teamcode.autonomous.SensorWaits;
import org.firstinspires.ftc.teamcode.autonomous.AutoRoutes;

import java.util.function.LongSupplier;

/**
 * One place that builds the robot-state inputs the AI sees, so every AI opmode (training, live
 * TeleOp, autonomous test) feeds it identical values. Create one per opmode and call read()
 * every loop (it needs the previous call to estimate velocity).
 *
 *  - pose: live Pedro pose, x/y in field inches, heading in degrees wrapped to [-180, 180)
 *  - velocity: estimated from pose changes (smoothed), in the robot's own frame
 *  - intake fill: elements in the queue / ELEMENT_CAPACITY, 1.0 = full
 *  - time remaining: seconds left in the current period
 *  - alliance: the alliance selected for this run
 */
public final class AIInputs {
    public static final double AUTO_PERIOD_SECONDS = 30.0;
    public static final double TELEOP_PERIOD_SECONDS = 120.0;

    private static final double VELOCITY_TIME_CONSTANT_S = 0.1;  // smoothing of the velocity estimate
    private static final double MIN_DT_S = 0.005;                 // don't differentiate over less than this

    private final LongSupplier clockNanos;
    private boolean hasPrevious = false;
    private double prevX;
    private double prevY;
    private double prevHeadingRad;
    private long prevNanos;
    private double fieldVx = 0.0;
    private double fieldVy = 0.0;
    private double omegaRadPerS = 0.0;

    public AIInputs() {
        this(System::nanoTime);
    }

    public AIInputs(LongSupplier clockNanos) {
        this.clockNanos = clockNanos;
    }

    /** Seconds left in a period of the given length, never below 0. */
    public static double timeRemaining(double periodSeconds, double elapsedSeconds) {
        return Math.max(0.0, periodSeconds - elapsedSeconds);
    }

    /**
     * Reads the current state. Call follower.update() and elementQueue.update() first.
     * Pass null for the queue when the sensors aren't available (reports an empty intake).
     */
    public RobotSnapshot read(Follower follower, ElementQueueSub queueOrNull, double timeRemainingSeconds,
                              AutoRoutes.Alliance alliance) {
        Pose pose = follower.pose();
        double x = pose.x();
        double y = pose.y();
        double heading = pose.heading();
        updateVelocity(x, y, heading);

        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double forward = fieldVx * cos + fieldVy * sin;
        double left = -fieldVx * sin + fieldVy * cos;
        double fill = queueOrNull == null
                ? 0.0
                : Math.min(1.0, queueOrNull.getQueueSize() / (double) SensorWaits.ELEMENT_CAPACITY);

        return new RobotSnapshot(
                x, y, normalizeDegrees(Math.toDegrees(heading)),
                forward, left, Math.toDegrees(omegaRadPerS),
                fill, Math.max(0.0, timeRemainingSeconds), alliance == AutoRoutes.Alliance.BLUE);
    }

    private void updateVelocity(double x, double y, double heading) {
        long now = clockNanos.getAsLong();
        if (!hasPrevious) {
            store(x, y, heading, now);
            hasPrevious = true;
            return;
        }
        double dt = (now - prevNanos) / 1e9;
        if (dt < MIN_DT_S) {
            return;  // too soon: keep the old estimate and the old reference sample
        }
        double rawVx = (x - prevX) / dt;
        double rawVy = (y - prevY) / dt;
        double rawOmega = wrapRadians(heading - prevHeadingRad) / dt;
        double alpha = 1.0 - Math.exp(-dt / VELOCITY_TIME_CONSTANT_S);
        fieldVx += alpha * (rawVx - fieldVx);
        fieldVy += alpha * (rawVy - fieldVy);
        omegaRadPerS += alpha * (rawOmega - omegaRadPerS);
        store(x, y, heading, now);
    }

    private void store(double x, double y, double heading, long nanos) {
        prevX = x;
        prevY = y;
        prevHeadingRad = heading;
        prevNanos = nanos;
    }

    private static double wrapRadians(double radians) {
        double r = radians % (2 * Math.PI);
        if (r > Math.PI) {
            r -= 2 * Math.PI;
        } else if (r <= -Math.PI) {
            r += 2 * Math.PI;
        }
        return r;
    }

    /** Wraps an angle into [-180, 180). */
    public static double normalizeDegrees(double degrees) {
        double d = degrees % 360.0;
        if (d >= 180.0) {
            d -= 360.0;
        } else if (d < -180.0) {
            d += 360.0;
        }
        return d;
    }
}
