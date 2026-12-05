package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import java.util.function.BooleanSupplier;
import java.util.function.IntToDoubleFunction;
import java.util.function.LongSupplier;

/**
 * Corrects odometry drift from the Limelight's measured RANGE to the alliance's goal AprilTag.
 *
 * Why range only: the camera rides on the turret, so the tag's bearing and the camera's
 * field pose depend on the turret angle, which this code doesn't know. The straight-line
 * distance to the tag does not. A range measurement fixes position error along the line to
 * the tag, and leaves sideways error and heading alone.
 *
 * It only runs when the robot is stopped at a shooting spot, and it can only nudge the pose
 * by MAX_CORRECTION_IN. It stays OFF until the alliance's tag is filled in below.
 */
public class Relocalizer {
    // ---- FIELD SETUP: fill these in. The tag's position is in Pedro field inches (same frame as your paths). ----
    public static final int BLUE_TAG_ID = -1;
    public static final double BLUE_TAG_X = Double.NaN;
    public static final double BLUE_TAG_Y = Double.NaN;
    public static final int RED_TAG_ID = -1;
    public static final double RED_TAG_X = Double.NaN;
    public static final double RED_TAG_Y = Double.NaN;

    /** Camera's distance ahead of the robot's tracking center toward the tag while aimed. 0 if mounted over the center. */
    public static final double CAMERA_FORWARD_OFFSET_IN = 0.0;

    // ---- Gates ----
    public static final int SAMPLES_NEEDED = 5;
    public static final long SETTLE_MS = 200;          // robot stopped + fresh frame before sampling
    public static final long SAMPLE_SPACING_MS = 40;
    public static final long TIMEOUT_MS = 700;         // must stay under SensorWaits.SPIN_UP_TIMEOUT_MS
    public static final double MIN_RANGE_IN = 12.0;
    public static final double MAX_RANGE_IN = 200.0;
    public static final double MAX_SAMPLE_SPREAD_IN = 3.0;
    public static final double MIN_CORRECTION_IN = 0.75;   // below this is noise
    public static final double MAX_CORRECTION_IN = 6.0;    // above this something is wrong: don't apply
    public static final double GAIN = 0.7;                 // fraction of the measured error applied

    public static final class Result {
        public final boolean apply;
        public final double x;
        public final double y;
        public final String message;

        Result(boolean apply, double x, double y, String message) {
            this.apply = apply;
            this.x = x;
            this.y = y;
            this.message = message;
        }
    }

    /** Pure math: decide whether and how to move the pose. No hardware involved. */
    public static Result compute(double x, double y, double tagX, double tagY, double[] ranges, int count) {
        if (count < SAMPLES_NEEDED) {
            return new Result(false, x, y, "skipped: " + count + "/" + SAMPLES_NEEDED + " range samples");
        }
        double min = Double.MAX_VALUE;
        double max = -Double.MAX_VALUE;
        double sum = 0;
        for (int i = 0; i < count; i++) {
            min = Math.min(min, ranges[i]);
            max = Math.max(max, ranges[i]);
            sum += ranges[i];
        }
        if (max - min > MAX_SAMPLE_SPREAD_IN) {
            return new Result(false, x, y, String.format("rejected: unstable range (spread %.1f in)", max - min));
        }
        double measured = sum / count + CAMERA_FORWARD_OFFSET_IN;
        if (measured < MIN_RANGE_IN || measured > MAX_RANGE_IN) {
            return new Result(false, x, y, String.format("rejected: range %.1f in out of bounds", measured));
        }
        double dx = x - tagX;
        double dy = y - tagY;
        double odomRange = Math.hypot(dx, dy);
        if (odomRange < 1.0) {
            return new Result(false, x, y, "rejected: pose is on top of the tag");
        }
        double error = measured - odomRange;
        if (Math.abs(error) > MAX_CORRECTION_IN) {
            return new Result(false, x, y,
                    String.format("rejected: range off by %.1f in (limit %.1f)", error, MAX_CORRECTION_IN));
        }
        if (Math.abs(error) < MIN_CORRECTION_IN) {
            return new Result(false, x, y, String.format("no change: within noise (%.2f in)", error));
        }
        double newRange = odomRange + GAIN * error;
        double scale = newRange / odomRange;
        return new Result(true, tagX + dx * scale, tagY + dy * scale,
                String.format("moved %.2f in %s the tag", Math.abs(GAIN * error), error > 0 ? "away from" : "toward"));
    }

    public static int tagIdFor(AutoRoutes.Alliance alliance) {
        return alliance == AutoRoutes.Alliance.BLUE ? BLUE_TAG_ID : RED_TAG_ID;
    }

    public static double tagXFor(AutoRoutes.Alliance alliance) {
        return alliance == AutoRoutes.Alliance.BLUE ? BLUE_TAG_X : RED_TAG_X;
    }

    public static double tagYFor(AutoRoutes.Alliance alliance) {
        return alliance == AutoRoutes.Alliance.BLUE ? BLUE_TAG_Y : RED_TAG_Y;
    }

    /** Range the odometry pose predicts to the alliance tag (NaN if not configured). For calibration readouts. */
    public static double expectedRange(AutoRoutes.Alliance alliance, double x, double y) {
        return Math.hypot(x - tagXFor(alliance), y - tagYFor(alliance));
    }

    // ---- instance: sampling + applying as an Ivy command ----------------------------------------

    private final int tagId;
    private final double tagX;
    private final double tagY;
    private final Follower follower;
    private final IntToDoubleFunction rangeToTag;   // tag id -> range in inches, or <= 0 if not seen
    private final BooleanSupplier aimed;
    private final LongSupplier clockMs;

    private final double[] samples = new double[SAMPLES_NEEDED];
    private int count;
    private long beginMs;
    private long lastSampleMs;
    private String result = "Relocalize: not run";

    public Relocalizer(AutoRoutes.Alliance alliance, Follower follower, IntToDoubleFunction rangeToTagOrNull,
                       BooleanSupplier aimed) {
        this(alliance, follower, rangeToTagOrNull, aimed, () -> System.nanoTime() / 1_000_000L);
    }

    public Relocalizer(AutoRoutes.Alliance alliance, Follower follower, IntToDoubleFunction rangeToTagOrNull,
                       BooleanSupplier aimed, LongSupplier clockMs) {
        this(tagIdFor(alliance), tagXFor(alliance), tagYFor(alliance), follower, rangeToTagOrNull, aimed, clockMs);
    }

    /** Explicit tag (used by the constructors above, and handy for testing). */
    public Relocalizer(int tagId, double tagX, double tagY, Follower follower, IntToDoubleFunction rangeToTagOrNull,
                       BooleanSupplier aimed, LongSupplier clockMs) {
        this.tagId = tagId;
        this.tagX = tagX;
        this.tagY = tagY;
        this.follower = follower;
        this.rangeToTag = rangeToTagOrNull;
        this.aimed = aimed;
        this.clockMs = clockMs;
    }

    public boolean isConfigured() {
        return rangeToTag != null && tagId >= 0 && !Double.isNaN(tagX) && !Double.isNaN(tagY);
    }

    public String getResult() {
        return result;
    }

    /** Sample the tag range for a moment, then nudge the pose if the measurement is trustworthy. */
    public Command step() {
        if (!isConfigured()) {
            return instant(() -> result = rangeToTag == null
                    ? "Relocalize: off (no Limelight)"
                    : "Relocalize: off (tag not configured)");
        }
        return sequential(
                instant(this::begin),
                race(waitUntil(this::collectSamples), waitMs(TIMEOUT_MS)),
                instant(this::apply));
    }

    private void begin() {
        count = 0;
        beginMs = clockMs.getAsLong();
        lastSampleMs = Long.MIN_VALUE / 2;
    }

    private boolean collectSamples() {
        long now = clockMs.getAsLong();
        if (now - beginMs < SETTLE_MS) {
            return false;
        }
        if (count < SAMPLES_NEEDED && now - lastSampleMs >= SAMPLE_SPACING_MS && aimed.getAsBoolean()) {
            double range = rangeToTag.applyAsDouble(tagId);
            if (range > 0) {
                samples[count++] = range;
                lastSampleMs = now;
            }
        }
        return count >= SAMPLES_NEEDED;
    }

    private void apply() {
        Pose pose = follower.pose();
        Result r = compute(pose.x(), pose.y(), tagX, tagY, samples, count);
        if (r.apply) {
            follower.setPose(new Pose(r.x, r.y, pose.heading()));
        }
        result = "Relocalize: " + r.message;
    }
}
