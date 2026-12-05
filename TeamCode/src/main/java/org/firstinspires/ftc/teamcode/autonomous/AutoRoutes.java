package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;

/**
 * Every autonomous routine, as data + a builder, selectable by alliance / position / cycles.
 * The poses and path shapes here are the exact values from the six old PedroJosh* autos.
 */
public final class AutoRoutes {
    private AutoRoutes() {}

    // Must be declared before the Route constants below: their start poses are built from it.
    private static final PoseFactory POSES = PoseFactory.degrees();

    public enum Alliance { BLUE, RED }
    public enum Position { UP, DOWN }

    public interface RoutineBuilder {
        Command build(AutoContext ctx);
    }

    public static final class Route {
        public final String name;
        public final Pose start;
        private final RoutineBuilder builder;

        Route(String name, Pose start, RoutineBuilder builder) {
            this.name = name;
            this.start = start;
            this.builder = builder;
        }

        public Command build(AutoContext ctx) {
            return builder.build(ctx);
        }
    }

    public static final Route BLUE_DOWN = new Route(
            "Blue Down: wait 10s, shoot, move", BlueDown.START, BlueDown::build);
    public static final Route RED_DOWN = new Route(
            "Red Down: wait 10s, shoot, move", RedDown.START, RedDown::build);
    public static final Route BLUE_UP = new Route(
            "Blue Up: shoot, move", BlueUp.START, BlueUp::build);
    public static final Route RED_UP = new Route(
            "Red Up: shoot, move", RedUp.START, RedUp::build);
    public static final Route BLUE_UP_TWO_SHOT = new Route(
            "Blue Up Two-Shot: shoot, intake cycle, shoot, park", BlueUpTwoShot.START, BlueUpTwoShot::build);
    public static final Route RED_UP_TWO_SHOT = new Route(
            "Red Up Two-Shot: shoot, intake cycle, shoot, park", RedUpTwoShot.START, RedUpTwoShot::build);

    /** Highest cycle count available for a start position. */
    public static int maxCycles(Position position) {
        return position == Position.UP ? 1 : 0;
    }

    /** The route for a selection, or null if that combination has no routine. */
    public static Route get(Alliance alliance, Position position, int cycles) {
        boolean blue = alliance == Alliance.BLUE;
        if (position == Position.DOWN) {
            return cycles == 0 ? (blue ? BLUE_DOWN : RED_DOWN) : null;
        }
        if (cycles == 0) {
            return blue ? BLUE_UP : RED_UP;
        }
        if (cycles == 1) {
            return blue ? BLUE_UP_TWO_SHOT : RED_UP_TWO_SHOT;
        }
        return null;
    }

    // ---- shared steps ----------------------------------------------------------------------

    private static Pose pose(double x, double y, double headingDegrees) {
        return POSES.of(x, y, headingDegrees);
    }

    /**
     * One volley: pick the shot speed (distance lookup if a tag is in view, else the default) and
     * spin up; while spinning up, correct odometry from the tag range (it can't take longer than
     * the spin-up timeout); then feed until the volley has left.
     */
    private static void addSpinUpAndFeed(List<Command> steps, AutoContext ctx) {
        steps.add(instant(() -> ctx.aim.spinUpForShot()));
        steps.add(parallel(ctx.waits.spinUpReady(), ctx.relocalizer.step()));   // was waitMs(1000)
        steps.add(instant(() -> ctx.intake.setPower(1.0)));
        steps.add(ctx.waits.feedDone());                                         // was waitMs(2000)
    }

    private static void addStopShooterAndIntake(List<Command> steps, AutoContext ctx) {
        steps.add(instant(() -> {
            ctx.shooter.stop();
            ctx.intake.setPower(0.0);
        }));
    }

    private static Command finish(List<Command> steps) {
        return sequential(steps.toArray(new Command[0]));
    }

    public static Command volley(AutoContext ctx) {
        List<Command> steps = new ArrayList<>();
        addSpinUpAndFeed(steps, ctx);
        addStopShooterAndIntake(steps, ctx);
        return finish(steps);
    }

    // ---- Blue Down -------------------------------------------------------------------------

    private static final class BlueDown {
        static final Pose START = pose(81.3385, 8.9561, 90);
        static final Pose PATH1 = pose(131.148, 22.2324, 180);
        static final Pose PATH1_CONTROL1 = pose(77.7772, 24.7625, 0);

        static Path path1() {
            return Paths.curve(START, PATH1_CONTROL1, PATH1).linear(START, PATH1);
        }

        static Command build(AutoContext ctx) {
            List<Command> steps = new ArrayList<>();
            steps.add(waitMs(10000));
            addSpinUpAndFeed(steps, ctx);
            addStopShooterAndIntake(steps, ctx);
            steps.add(follow(ctx.follower, path1()));
            return finish(steps);
        }
    }

    // ---- Red Down --------------------------------------------------------------------------

    private static final class RedDown {
        static final Pose START = pose(59.9464, 132.1573, 270);
        static final Pose PATH1 = pose(11.5508, 120.1211, 0);
        static final Pose PATH1_CONTROL1 = pose(70.4384, 108.7603, 0);
        static final Pose PATH1_CONTROL2 = pose(55.899, 95.6229, 0);

        static Path path1() {
            return Paths.curve(START, PATH1_CONTROL1, PATH1_CONTROL2, PATH1).linear(START, PATH1);
        }

        static Command build(AutoContext ctx) {
            List<Command> steps = new ArrayList<>();
            steps.add(waitMs(10000));
            addSpinUpAndFeed(steps, ctx);
            addStopShooterAndIntake(steps, ctx);
            steps.add(follow(ctx.follower, path1()));
            return finish(steps);
        }
    }

    // ---- Blue Up ---------------------------------------------------------------------------

    private static final class BlueUp {
        static final Pose START = pose(84.3, 131.9081, -90);
        static final Pose PATH1 = pose(84.9, 111.3392, -90);
        static final Pose POINT2_START = pose(84.9, 111.3392, -90);
        static final Pose POINT2 = pose(130.9826, 48.1921, 180);
        static final Pose POINT2_CONTROL1 = pose(125.151, 99.9105, 0);

        static Path path1() {
            return Paths.line(START, PATH1).linear(START, PATH1);
        }

        static Path path2() {
            return Paths.curve(POINT2_START, POINT2_CONTROL1, POINT2).linear(POINT2_START, POINT2);
        }

        static Command build(AutoContext ctx) {
            List<Command> steps = new ArrayList<>();
            addSpinUpAndFeed(steps, ctx);
            addStopShooterAndIntake(steps, ctx);
            steps.add(follow(ctx.follower, path1()));
            steps.add(follow(ctx.follower, path2()));
            return finish(steps);
        }
    }

    // ---- Red Up ----------------------------------------------------------------------------

    private static final class RedUp {
        static final Pose START = pose(56.3116, 9.2982, 90);
        static final Pose PATH1 = pose(56.31, 25.1993, 90);
        static final Pose POINT2_START = pose(56.31, 25.1993, 90);
        static final Pose POINT2 = pose(10.366, 92.0388, 0);
        static final Pose POINT2_CONTROL1 = pose(21.8562, 31.312, 0);

        static Path path1() {
            return Paths.line(START, PATH1).linear(START, PATH1);
        }

        static Path path2() {
            return Paths.curve(POINT2_START, POINT2_CONTROL1, POINT2).linear(POINT2_START, POINT2);
        }

        static Command build(AutoContext ctx) {
            List<Command> steps = new ArrayList<>();
            addSpinUpAndFeed(steps, ctx);
            addStopShooterAndIntake(steps, ctx);
            steps.add(follow(ctx.follower, path1()));
            steps.add(follow(ctx.follower, path2()));
            return finish(steps);
        }
    }

    // ---- Blue Up Two-Shot ------------------------------------------------------------------

    private static final class BlueUpTwoShot {
        static final Pose START = pose(84.6635, 132.4161, 270);
        static final Pose INTAKE_END = pose(132.0205, 132.3758, 0);
        static final Pose INTAKE_CONTROL1 = pose(81.2392, 94.5843, 0);
        static final Pose INTAKE_CONTROL2 = pose(129.6348, 135.0611, 0);
        static final Pose INTAKE_CONTROL3 = pose(80.5122, 131.4003, 0);
        static final Pose INTAKE_CONTROL4 = pose(116.1858, 131.9455, 0);
        static final Pose INTAKE_SEGMENT1_START = pose(132.0205, 132.3758, 270);
        static final Pose INTAKE_SEGMENT1_END = pose(132.0205, 132.3758, 0);
        static final Pose INTAKE_SEGMENT2_START = pose(132.0205, 132.3758, 0);
        static final Pose INTAKE_SEGMENT2_END = pose(132.0205, 132.3758, 0);
        static final Pose GO_TO_SHOOT = pose(82.1657, 9.0753, 90);
        static final Pose GO_TO_SHOOT_CONTROL1 = pose(74.8003, 128.6482, 0);
        static final Pose GO_TO_SHOOT_CONTROL2 = pose(79.0063, 136.4891, 0);
        static final Pose GO_TO_SHOOT_CONTROL3 = pose(78.2794, 83.2124, 0);
        static final Pose GO_TO_SHOOT_SEGMENT1_START = pose(82.1657, 9.0753, 0);
        static final Pose GO_TO_SHOOT_SEGMENT1_END = pose(82.1657, 9.0753, 90);
        static final Pose GO_TO_SHOOT_SEGMENT2_START = pose(82.1657, 9.0753, 90);
        static final Pose GO_TO_SHOOT_SEGMENT2_END = pose(82.1657, 9.0753, 90);
        static final Pose PARK_START = pose(82.1657, 9.0753, 90);
        static final Pose PARK = pose(129.1407, 22.0999, 180);
        static final Pose PARK_CONTROL1 = pose(76.6696, 34.1417, 0);

        static Path intakePath() {
            return Paths.curve(START, INTAKE_CONTROL1, INTAKE_CONTROL2, INTAKE_CONTROL3, INTAKE_CONTROL4, INTAKE_END).heading(Interpolator.piecewise().until(0.644, Interpolator.linear(INTAKE_SEGMENT1_START, INTAKE_SEGMENT1_END)).until(1, Interpolator.linear(INTAKE_SEGMENT2_START, INTAKE_SEGMENT2_END))).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
        }

        static Path goToShoot() {
            return Paths.curve(INTAKE_END, GO_TO_SHOOT_CONTROL1, GO_TO_SHOOT_CONTROL2, GO_TO_SHOOT_CONTROL3, GO_TO_SHOOT).heading(Interpolator.piecewise().until(0.572, Interpolator.linear(GO_TO_SHOOT_SEGMENT1_START, GO_TO_SHOOT_SEGMENT1_END)).until(1, Interpolator.linear(GO_TO_SHOOT_SEGMENT2_START, GO_TO_SHOOT_SEGMENT2_END)));
        }

        static Path park() {
            return Paths.curve(PARK_START, PARK_CONTROL1, PARK).linear(PARK_START, PARK);
        }

        static Command build(AutoContext ctx) {
            return twoShotRoutine(ctx, intakePath(), goToShoot(), park());
        }
    }

    // ---- Red Up Two-Shot -------------------------------------------------------------------

    private static final class RedUpTwoShot {
        static final Pose START = pose(56.6231, 8.8308, 90);
        static final Pose INTAKE_END = pose(9.2661, 8.7905, 180);
        static final Pose INTAKE_CONTROL1 = pose(52.0564, 39.5421, 0);
        static final Pose INTAKE_CONTROL2 = pose(38.6594, 2.0511, 0);
        static final Pose INTAKE_CONTROL3 = pose(52.368, 8.0226, 0);
        static final Pose INTAKE_SEGMENT1_START = pose(9.2661, 8.7905, 90);
        static final Pose INTAKE_SEGMENT1_END = pose(9.2661, 8.7905, 180);
        static final Pose INTAKE_SEGMENT2_START = pose(9.2661, 8.7905, 180);
        static final Pose INTAKE_SEGMENT2_END = pose(9.2661, 8.7905, 180);
        static final Pose GO_TO_SHOOT = pose(60.2596, 132.4004, -90);
        static final Pose GO_TO_SHOOT_CONTROL1 = pose(79.9929, 20.9005, 0);
        static final Pose GO_TO_SHOOT_CONTROL2 = pose(49.6159, 0, 0);
        static final Pose GO_TO_SHOOT_SEGMENT1_START = pose(60.2596, 132.4004, 180);
        static final Pose GO_TO_SHOOT_SEGMENT1_END = pose(60.2596, 132.4004, 270);
        static final Pose GO_TO_SHOOT_SEGMENT2_START = pose(60.2596, 132.4004, -90);
        static final Pose GO_TO_SHOOT_SEGMENT2_END = pose(60.2596, 132.4004, 270);
        static final Pose PARK_START = pose(60.2596, 132.4004, 270);
        static final Pose PARK = pose(12.2036, 121.5882, 0);
        static final Pose PARK_CONTROL1 = pose(46.1368, 94.2727, 0);

        static Path intakePath() {
            return Paths.curve(START, INTAKE_CONTROL1, INTAKE_CONTROL2, INTAKE_CONTROL3, INTAKE_END).heading(Interpolator.piecewise().until(0.393, Interpolator.linear(INTAKE_SEGMENT1_START, INTAKE_SEGMENT1_END)).until(1, Interpolator.linear(INTAKE_SEGMENT2_START, INTAKE_SEGMENT2_END))).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
        }

        static Path goToShoot() {
            return Paths.curve(INTAKE_END, GO_TO_SHOOT_CONTROL1, GO_TO_SHOOT_CONTROL2, GO_TO_SHOOT).heading(Interpolator.piecewise().until(0.431, Interpolator.linear(GO_TO_SHOOT_SEGMENT1_START, GO_TO_SHOOT_SEGMENT1_END)).until(1, Interpolator.linear(GO_TO_SHOOT_SEGMENT2_START, GO_TO_SHOOT_SEGMENT2_END)));
        }

        static Path park() {
            return Paths.curve(PARK_START, PARK_CONTROL1, PARK).linear(PARK_START, PARK);
        }

        static Command build(AutoContext ctx) {
            return twoShotRoutine(ctx, intakePath(), goToShoot(), park());
        }
    }

    // Shared by both two-shot routes: shoot, drive through the intake path with the intake
    // running, come back and shoot again, then park.
    private static Command twoShotRoutine(AutoContext ctx, Path intakePath, Path goToShoot, Path park) {
        List<Command> steps = new ArrayList<>();
        addSpinUpAndFeed(steps, ctx);
        steps.add(instant(() -> ctx.shooter.stop()));   // intake keeps running into the intake path
        steps.add(waitMs(500));
        steps.add(follow(ctx.follower, intakePath));
        steps.add(ctx.waits.intakeFull());              // was waitMs(5000)
        steps.add(instant(() -> ctx.intake.setPower(0.0)));
        steps.add(follow(ctx.follower, goToShoot));
        addSpinUpAndFeed(steps, ctx);
        addStopShooterAndIntake(steps, ctx);
        steps.add(follow(ctx.follower, park));
        return finish(steps);
    }
}
