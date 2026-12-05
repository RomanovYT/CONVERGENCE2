package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.AI.FireGate;
import org.firstinspires.ftc.teamcode.AI.GridParser;
import org.firstinspires.ftc.teamcode.AI.NeuralNetwork;
import org.firstinspires.ftc.teamcode.AI.RobotSnapshot;
import org.firstinspires.ftc.teamcode.AI.StateVectorizer;
import org.firstinspires.ftc.teamcode.AI.StrategyAction;
import org.firstinspires.ftc.teamcode.AI.TargetProjector;
import org.firstinspires.ftc.teamcode.AI.DecisionGovernor;

import java.util.List;
import java.util.function.LongSupplier;

/**
 * Carries out the strategic AI's choices with PedroPathing: the network picks WHERE to go and
 * WHEN to fire, this class turns that into a path or a volley and runs it to the end. One thing
 * at a time: while a path or volley is running, new choices wait.
 */
public class StrategyExecutor {
    public static final double ARRIVE_RADIUS_IN = 6.0;   // closer than this to a zone counts as "already there"

    private final AutoContext ctx;
    private final AutoRoutes.Alliance alliance;
    private final LongSupplier clockMs;

    private double chaseFovDegrees = TargetProjector.WEBCAM_FOV_DEG;   // NaN = chasing disabled
    private boolean busy = false;
    private String status = "idle";
    private long lastVolleyEndMs = Long.MIN_VALUE / 2;
    private DecisionGovernor governorToAcknowledge;

    public StrategyExecutor(AutoContext ctx, AutoRoutes.Alliance alliance) {
        this(ctx, alliance, () -> System.nanoTime() / 1_000_000L);
    }

    public StrategyExecutor(AutoContext ctx, AutoRoutes.Alliance alliance, LongSupplier clockMs) {
        this.ctx = ctx;
        this.alliance = alliance;
        this.clockMs = clockMs;
    }

    public boolean isBusy() {
        return busy;
    }

    /** Overrides the webcam field of view used for CHASE actions (NaN disables them). */
    public void setChaseFov(double fovDegrees) {
        this.chaseFovDegrees = fovDegrees;
    }

    public String getStatus() {
        return status;
    }

    /** Lets a fire request be consumed once it has been acted on (or refused as too soon). */
    public void setGovernor(DecisionGovernor governor) {
        this.governorToAcknowledge = governor;
    }

    /** Call every loop with the latest stable choices. */
    public void update(RobotSnapshot robot, List<GridParser.DetectedObject> detections, DecisionGovernor.Output choice) {
        if (busy) {
            return;
        }
        if (choice.fire) {
            double speed = Math.hypot(robot.forwardVelocity, robot.leftVelocity);
            String blocked = FireGate.blockReason(false, speed, ctx.aim.isAimedOrBlind(),
                    robot.timeRemainingSeconds, clockMs.getAsLong() - lastVolleyEndMs);
            if (blocked == null) {
                startVolley();
                return;
            }
            status = "fire blocked: " + blocked;
        }
        if (choice.action != StrategyAction.STAY) {
            startNavigation(choice.action, detections);
        }
    }

    /** Stops everything and holds position (kill switch / safety trip). */
    public void cancelAll() {
        Scheduler.reset();
        busy = false;
        status = "cancelled";
        ctx.shooter.stop();
        ctx.intake.setPower(0.0);
        ManualDrive.driveOrHold(ctx.follower, 0.0, 0.0, 0.0);
    }

    private void startVolley() {
        busy = true;
        status = "firing";
        if (governorToAcknowledge != null) {
            governorToAcknowledge.acknowledgeFire();
        }
        schedule(sequential(
                AutoRoutes.volley(ctx),
                instant(() -> {
                    lastVolleyEndMs = clockMs.getAsLong();
                    busy = false;
                    status = "idle";
                })));
    }

    private void startNavigation(StrategyAction action, List<GridParser.DetectedObject> detections) {
        Pose from = ctx.follower.pose();
        Pose to;
        String label = action.name();

        Zones.Zone zone = Zones.zoneFor(action);
        if (zone != null) {
            to = Zones.get(alliance, zone);
            if (Math.hypot(to.x() - from.x(), to.y() - from.y()) < ARRIVE_RADIUS_IN) {
                status = "at " + zone;
                return;
            }
        } else if (action.chaseSlot() > 0) {
            to = chaseTarget(from, action.chaseSlot(), detections);
            if (to == null) {
                status = label + ": nothing to chase" + (Double.isNaN(chaseFovDegrees) ? " (webcam FOV not configured)" : "");
                return;
            }
        } else {
            return;
        }

        Path path = Paths.line(from, to).linear(from, to);
        busy = true;
        status = label;
        schedule(sequential(
                follow(ctx.follower, path),
                instant(() -> {
                    busy = false;
                    status = "idle";
                })));
    }

    private Pose chaseTarget(Pose from, int slot, List<GridParser.DetectedObject> detections) {
        if (Double.isNaN(chaseFovDegrees)) {
            return null;
        }
        List<GridParser.DetectedObject> targets = StateVectorizer.getTopTargets(detections);
        if (slot > targets.size()) {
            return null;
        }
        GridParser.DetectedObject target = targets.get(slot - 1);
        double screenX = (target.gridX + target.relativeX) / NeuralNetwork.GRID_SIZE;
        double[] hop = TargetProjector.hopToward(from.x(), from.y(), Math.toDegrees(from.heading()), screenX,
                chaseFovDegrees, TargetProjector.HOP_INCHES);
        return new Pose(hop[0], hop[1], Math.toRadians(hop[2]));
    }
}
