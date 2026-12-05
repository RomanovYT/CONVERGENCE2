package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

/**
 * Init-time choice of alliance and starting position for the AI opmodes, so the follower's pose is
 * always in the field frame (a wrong pose makes every logged pose and the AI's zone logic wrong).
 *
 *   gamepad1 D-pad left  = Blue        D-pad right = Red
 *   gamepad1 D-pad up / down = next / previous start position:
 *       AUTO_END (where the last autonomous finished), SHOOT_A, SHOOT_B, INTAKE, PARK
 *
 * Place the robot at the pose shown before pressing start.
 */
public final class AllianceStartSelector {
    public enum StartOption { AUTO_END, SHOOT_A, SHOOT_B, INTAKE, PARK }

    private AutoRoutes.Alliance alliance;
    private int optionIndex;
    private boolean prevLeft, prevRight, prevUp, prevDown;

    public AllianceStartSelector(AutoRoutes.Alliance defaultAlliance, StartOption defaultOption) {
        this.alliance = defaultAlliance;
        this.optionIndex = defaultOption.ordinal();
    }

    /** Defaults for a TeleOp: the alliance of the last autonomous, starting where it ended (if one ran). */
    public static AllianceStartSelector forTeleOp() {
        return new AllianceStartSelector(
                OpModeStorage.alliance != null ? OpModeStorage.alliance : AutoRoutes.Alliance.RED,
                hasAutoEndPose() ? StartOption.AUTO_END : StartOption.SHOOT_A);
    }

    /** False while the stored end pose is still the (0, 0, 0) default, i.e. no autonomous has run. */
    public static boolean hasAutoEndPose() {
        Pose p = OpModeStorage.autonomousEndPose;
        return !(p.x() == 0 && p.y() == 0 && p.heading() == 0);
    }

    /** Call every init loop. Each press changes the selection once. */
    public void update(Gamepad gamepad) {
        boolean left = gamepad.dpad_left;
        boolean right = gamepad.dpad_right;
        boolean up = gamepad.dpad_up;
        boolean down = gamepad.dpad_down;
        int count = StartOption.values().length;
        if (left && !prevLeft) {
            alliance = AutoRoutes.Alliance.BLUE;
        }
        if (right && !prevRight) {
            alliance = AutoRoutes.Alliance.RED;
        }
        if (up && !prevUp) {
            optionIndex = (optionIndex + 1) % count;
        }
        if (down && !prevDown) {
            optionIndex = (optionIndex + count - 1) % count;
        }
        prevLeft = left;
        prevRight = right;
        prevUp = up;
        prevDown = down;
    }

    public AutoRoutes.Alliance getAlliance() {
        return alliance;
    }

    public StartOption getOption() {
        return StartOption.values()[optionIndex];
    }

    /** True unless AUTO_END is selected but no autonomous has run (its pose would be the meaningless default). */
    public boolean isPoseTrusted() {
        return getOption() != StartOption.AUTO_END || hasAutoEndPose();
    }

    public Pose getStartPose() {
        switch (getOption()) {
            case AUTO_END: return OpModeStorage.autonomousEndPose;
            case SHOOT_A: return Zones.get(alliance, Zones.Zone.SHOOT_A);
            case SHOOT_B: return Zones.get(alliance, Zones.Zone.SHOOT_B);
            case INTAKE: return Zones.get(alliance, Zones.Zone.INTAKE);
            default: return Zones.get(alliance, Zones.Zone.PARK);
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        Pose p = getStartPose();
        telemetry.addData("Alliance", alliance + "   (D-pad left = Blue, right = Red)");
        telemetry.addData("Start position", getOption() + "   (D-pad up / down)");
        telemetry.addData("Place robot at", "x=%.1f  y=%.1f  heading=%.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        if (!isPoseTrusted()) {
            telemetry.addData("WARNING", "no autonomous has run, so there is no end pose: pick a start position with D-pad up/down");
        }
    }
}
