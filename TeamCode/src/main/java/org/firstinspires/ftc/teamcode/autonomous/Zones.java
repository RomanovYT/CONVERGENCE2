package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.AI.StrategyAction;

/**
 * The named places the strategic AI can send the robot, per alliance, in Pedro field inches.
 * These are the spots your autonomous routines already drive to; edit them to match the field.
 *
 *   SHOOT_A  where the "Up" autos start and take their first shot
 *   SHOOT_B  where the two-shot autos go for their second shot
 *   INTAKE   the end of the two-shot intake path
 *   PARK     the two-shot park spot
 */
public final class Zones {
    private Zones() {}

    public enum Zone { SHOOT_A, SHOOT_B, INTAKE, PARK }

    private static final PoseFactory POSES = PoseFactory.degrees();

    private static final Pose[] BLUE = {
            POSES.of(84.6635, 132.4161, 270),   // SHOOT_A
            POSES.of(82.1657, 9.0753, 90),      // SHOOT_B
            POSES.of(132.0205, 132.3758, 0),    // INTAKE
            POSES.of(129.1407, 22.0999, 180),   // PARK
    };

    private static final Pose[] RED = {
            POSES.of(56.6231, 8.8308, 90),      // SHOOT_A
            POSES.of(60.2596, 132.4004, 270),   // SHOOT_B
            POSES.of(9.2661, 8.7905, 180),      // INTAKE
            POSES.of(12.2036, 121.5882, 0),     // PARK
    };

    public static Pose get(AutoRoutes.Alliance alliance, Zone zone) {
        return (alliance == AutoRoutes.Alliance.BLUE ? BLUE : RED)[zone.ordinal()];
    }

    /** The zone a GO_* action drives to, or null for STAY / CHASE_*. */
    public static Zone zoneFor(StrategyAction action) {
        switch (action) {
            case GO_SHOOT_A: return Zone.SHOOT_A;
            case GO_SHOOT_B: return Zone.SHOOT_B;
            case GO_INTAKE: return Zone.INTAKE;
            case GO_PARK: return Zone.PARK;
            default: return null;
        }
    }
}
