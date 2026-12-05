package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSub;
import org.firstinspires.ftc.teamcode.subsystems.ElementQueueSub;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.LongSupplier;
import java.util.function.Supplier;

/**
 * Autonomous waits that end on a sensor condition instead of a fixed timer.
 *
 * Every wait is "condition OR timeout": the timeout defaults are the old fixed timer values, so
 * the worst case is the same as before and a dead/miswired sensor just falls back to the timer.
 * Each wait also records how it ended ("OK" or "TIMEOUT") so you can see on the Driver Station
 * which sensors are actually triggering.
 */
public class SensorWaits {
    // ---- Tunables (timeouts = the old fixed timers) ----
    public static final long SPIN_UP_TIMEOUT_MS = 1000;
    public static final double SPIN_UP_TOLERANCE_RPM = 100.0; // "at speed" = within this of the target...
    public static final long SPIN_UP_STABLE_MS = 100;         // ...continuously for this long

    public static final long FEED_TIMEOUT_MS = 2000;
    public static final int ELEMENT_CAPACITY = 3;   // most elements the robot can hold. SET TO YOUR ROBOT.
    public static final long SHOT_CLEAR_MS = 400;   // after the last expected element leaves the chamber
    public static final long FEED_IDLE_MS = 750;    // no element for this long (after >= 1) = volley finished

    public static final long INTAKE_TIMEOUT_MS = 5000;
    public static final long INTAKE_SETTLE_MS = 300; // intake "full" must hold this long (last element fully in)

    private final ShooterSub shooter;
    private final ElementQueueSub queue;   // null = sensors unavailable -> fixed timers
    private final LongSupplier clockMs;
    private final BooleanSupplier aimed;   // extra spin-up condition (turret on target); always true if no aiming
    private final List<String> results = new ArrayList<>();

    public SensorWaits(ShooterSub shooter, ElementQueueSub queueOrNull) {
        this(shooter, queueOrNull, () -> true, () -> System.nanoTime() / 1_000_000L);
    }

    public SensorWaits(ShooterSub shooter, ElementQueueSub queueOrNull, BooleanSupplier aimedOrNull) {
        this(shooter, queueOrNull, aimedOrNull, () -> System.nanoTime() / 1_000_000L);
    }

    public SensorWaits(ShooterSub shooter, ElementQueueSub queueOrNull, BooleanSupplier aimedOrNull, LongSupplier clockMs) {
        this.shooter = shooter;
        this.queue = queueOrNull;
        this.aimed = aimedOrNull != null ? aimedOrNull : () -> true;
        this.clockMs = clockMs;
    }

    public boolean usesSensors() {
        return queue != null;
    }

    /** How each sensor wait ended so far, oldest first. */
    public List<String> getResults() {
        return new ArrayList<>(results);
    }

    /** Was: waitMs(1000) after starting the shooter. Ends when the flywheel is at its commanded speed and the turret is on target. */
    public Command spinUpReady() {
        HeldFor atSpeed = new HeldFor(
                () -> shooter.getTargetRpm() > 0
                        && shooter.isAtRpm(shooter.getTargetRpm(), SPIN_UP_TOLERANCE_RPM)
                        && aimed.getAsBoolean(),
                SPIN_UP_STABLE_MS);
        return waitFor("Spin-up", atSpeed::test, SPIN_UP_TIMEOUT_MS, atSpeed::reset,
                () -> String.format(" (%.0f rpm)", shooter.getRpm()));
    }

    /** Was: waitMs(2000) while feeding. Ends when the volley has left the chamber. */
    public Command feedDone() {
        if (queue == null) {
            return waitMs(FEED_TIMEOUT_MS);
        }
        FeedWatcher feed = new FeedWatcher();
        return waitFor("Feed", feed::isDone, FEED_TIMEOUT_MS, feed::begin,
                () -> " (" + feed.passes() + " passes)");
    }

    /** Was: waitMs(5000) at the end of the intake path. Ends when the intake holds a full load. */
    public Command intakeFull() {
        if (queue == null) {
            return waitMs(INTAKE_TIMEOUT_MS);
        }
        HeldFor full = new HeldFor(() -> queue.getQueueSize() >= ELEMENT_CAPACITY, INTAKE_SETTLE_MS);
        return waitFor("Intake", full::test, INTAKE_TIMEOUT_MS, full::reset,
                () -> " (" + queue.getQueueSize() + " held)");
    }

    // ---- internals -----------------------------------------------------------------------

    private Command waitFor(String label, BooleanSupplier condition, long timeoutMs, Runnable onStart,
                            Supplier<String> detail) {
        final long[] startMs = new long[1];
        final boolean[] met = new boolean[1];
        return sequential(
                instant(() -> {
                    startMs[0] = clockMs.getAsLong();
                    met[0] = false;
                    onStart.run();
                }),
                race(
                        waitUntil(() -> {
                            if (condition.getAsBoolean()) {
                                met[0] = true;
                                return true;
                            }
                            return false;
                        }),
                        waitMs(timeoutMs)),
                instant(() -> {
                    long elapsed = clockMs.getAsLong() - startMs[0];
                    results.add(label + (met[0] ? " OK " : " TIMEOUT ") + elapsed + "ms" + detail.get());
                }));
    }

    /** True once the condition has been continuously true for holdMs. */
    private final class HeldFor {
        private final BooleanSupplier condition;
        private final long holdMs;
        private long sinceMs = -1;

        HeldFor(BooleanSupplier condition, long holdMs) {
            this.condition = condition;
            this.holdMs = holdMs;
        }

        void reset() {
            sinceMs = -1;
        }

        boolean test() {
            if (!condition.getAsBoolean()) {
                sinceMs = -1;
                return false;
            }
            long now = clockMs.getAsLong();
            if (sinceMs < 0) {
                sinceMs = now;
            }
            return now - sinceMs >= holdMs;
        }
    }

    /**
     * A volley is done when either
     *  - ELEMENT_CAPACITY elements have left the chamber and SHOT_CLEAR_MS has passed, or
     *  - at least one has left and nothing new for FEED_IDLE_MS (fewer elements were loaded).
     * It uses the beam-break count, not the queue: preloads never pass the intake sensor, so the
     * queue can't tell you how many are left to shoot.
     */
    private final class FeedWatcher {
        private int baseline;
        private int lastCount;
        private long lastChangeMs;

        int passes() {
            return queue.getBeamPassCount() - baseline;
        }

        void begin() {
            baseline = queue.getBeamPassCount();
            lastCount = baseline;
            lastChangeMs = clockMs.getAsLong();
        }

        boolean isDone() {
            long now = clockMs.getAsLong();
            int count = queue.getBeamPassCount();
            if (count != lastCount) {
                lastCount = count;
                lastChangeMs = now;
            }
            int passes = count - baseline;
            if (passes >= ELEMENT_CAPACITY && now - lastChangeMs >= SHOT_CLEAR_MS) {
                return true;
            }
            return passes >= 1 && now - lastChangeMs >= FEED_IDLE_MS;
        }
    }
}
