package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.ivy.Scheduler.schedule;

import android.graphics.Color;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.ModuleSub;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSub;
import org.firstinspires.ftc.teamcode.subsystems.ElementQueueSub;
import org.firstinspires.ftc.teamcode.subsystems.TurretSub;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

/**
 * One autonomous for every alliance / start position / cycle count.
 *
 * Choose during INIT with gamepad1 (the robot's start pose follows the selection, so place the
 * robot where the telemetry says):
 *   X = Blue alliance        B = Red alliance
 *   D-pad up = Up start      D-pad down = Down start
 *   D-pad right / left = more / fewer intake cycles
 */
@Autonomous(name = "PedroJoshAuto", preselectTeleOp = "DummyTele")
public class PedroJoshAuto extends OpMode {

    private Follower follower;
    private final ShooterSub shooter = new ShooterSub();
    private final ElementQueueSub elementQueue = new ElementQueueSub();
    private final ModuleSub modules = new ModuleSub();
    private boolean sensorsOk = false;
    private SensorWaits waits;
    private final TurretSub turret = new TurretSub();
    private boolean turretOk = false;
    private AutoAim aim;
    private Relocalizer relocalizer;
    private DcMotor intake;

    private AutoRoutes.Alliance alliance = AutoRoutes.Alliance.BLUE;
    private AutoRoutes.Position position = AutoRoutes.Position.UP;
    private int cycles = 0;

    private AutoRoutes.Route appliedRoute = null;
    private boolean prevX, prevB, prevUp, prevDown, prevLeft, prevRight;

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        shooter.init(hardwareMap);
        modules.init(hardwareMap);

        // If the intake/chamber sensors aren't in the robot config, fall back to fixed timers
        // instead of failing the whole auto.
        try {
            elementQueue.init(hardwareMap);
            sensorsOk = true;
        } catch (RuntimeException e) {
            sensorsOk = false;
        }

        // Same idea for the Limelight/turret: without it, shots use the default RPM and no aiming.
        try {
            turret.init(hardwareMap);
            turret.setPipeline(TurretSub.getPipelineForAlliance(alliance));
            turretOk = true;
        } catch (RuntimeException e) {
            turretOk = false;
        }

        applySelection();
    }

    @Override
    public void init_loop() {
        modules.clearCache();

        readSelectionInput();
        applySelection();

        AutoRoutes.Route route = AutoRoutes.get(alliance, position, cycles);

        telemetry.addData("Sensors", sensorsOk ? "OK (sensor-triggered waits)" : "UNAVAILABLE (fixed timers)");
        telemetry.addData("Limelight/turret", turretOk ? ("OK (auto-aim on, pipeline " + turret.getPipeline() + ")") : "UNAVAILABLE (default RPM, no aiming)");
        telemetry.addLine("--- AUTO SELECTION (gamepad1) ---");
        telemetry.addData("Alliance", alliance + "   (X = Blue, B = Red)");
        telemetry.addData("Start position", position + "   (D-pad up / down)");
        telemetry.addData("Intake cycles", cycles + " of max " + AutoRoutes.maxCycles(position)
                + "   (D-pad right / left)");
        if (route != null) {
            addTagCalibrationReadout(route);
            telemetry.addData("Routine", route.name);
            telemetry.addData("Place robot at", "x=%.1f  y=%.1f  heading=%.0f deg",
                    route.start.x(), route.start.y(), Math.toDegrees(route.start.heading()));
        } else {
            telemetry.addData("Routine", "NONE for this selection");
        }
        telemetry.update();
    }

    @Override
    public void start() {
        AutoRoutes.Route route = AutoRoutes.get(alliance, position, cycles);
        if (route == null) {
            return;
        }
        aim = new AutoAim(turretOk ? turret : null, shooter, sensorsOk ? elementQueue : null);
        waits = new SensorWaits(shooter, sensorsOk ? elementQueue : null, aim::isAimedOrBlind);
        relocalizer = new Relocalizer(alliance, follower, turretOk ? turret::getRangeToTag : null, aim::isAimed);
        schedule(route.build(new AutoContext(follower, shooter, intake, waits, aim, relocalizer)));
    }

    @Override
    public void loop() {
        modules.clearCache();

        follower.update();
        if (sensorsOk) {
            elementQueue.update();
        }
        if (aim != null) {
            aim.update();
        }
        Scheduler.execute();

        telemetry.addData("Shooter RPM", "%.0f", shooter.getRpm());
        if (sensorsOk) {
            telemetry.addData("Beam passes / Queue", "%d / %d",
                    elementQueue.getBeamPassCount(), elementQueue.getQueueSize());
        }
        if (aim != null && aim.isAvailable()) {
            telemetry.addData("Aim", "%s  tx=%.1f  dist=%.1f in  shot RPM=%.0f (%s)",
                    aim.isAimed() ? "ON TARGET" : "searching/off",
                    turret.getTargetTx(), aim.getLastDistance(), aim.getLastRpm(),
                    aim.lastShotUsedLookup() ? "lookup" : "default");
        }
        if (relocalizer != null) {
            telemetry.addLine(relocalizer.getResult());
        }
        if (waits != null) {
            for (String result : waits.getResults()) {
                telemetry.addLine(result);
            }
        }

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose();
        OpModeStorage.alliance = alliance;
    }

    // With the robot placed at the start pose, compares the Limelight's measured range to the
    // alliance tag with what odometry predicts. A consistent gap means the camera isn't over the
    // robot center (set Relocalizer.CAMERA_FORWARD_OFFSET_IN) or the tag position is off.
    private void addTagCalibrationReadout(AutoRoutes.Route route) {
        int tagId = Relocalizer.tagIdFor(alliance);
        double expected = Relocalizer.expectedRange(alliance, route.start.x(), route.start.y());
        if (!turretOk || tagId < 0 || Double.isNaN(expected)) {
            telemetry.addData("Tag range check", "off (Relocalizer tag not configured)");
            return;
        }
        double measured = turret.getRangeToTag(tagId);
        if (measured <= 0) {
            telemetry.addData("Tag range check", "tag %d not in view (expected %.1f in)", tagId, expected);
        } else {
            telemetry.addData("Tag range check", "measured %.1f in, odometry says %.1f in (diff %.1f)",
                    measured, expected, measured - expected);
        }
    }

    // Edge-triggered: one change per button press.
    private void readSelectionInput() {
        boolean x = gamepad1.x;
        boolean b = gamepad1.b;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;

        if (x && !prevX) {
            alliance = AutoRoutes.Alliance.BLUE;
            modules.setLedColor(Color.BLUE);
        }
        if (b && !prevB) {
            alliance = AutoRoutes.Alliance.RED;
            modules.setLedColor(Color.RED);
        }
        if (up && !prevUp) {
            position = AutoRoutes.Position.UP;
        }
        if (down && !prevDown) {
            position = AutoRoutes.Position.DOWN;
        }
        if (right && !prevRight) {
            cycles++;
            modules.setFlash(true);
        }
        if (left && !prevLeft) {
            cycles--;
            modules.setFlash(false);
        }
        cycles = Math.max(0, Math.min(cycles, AutoRoutes.maxCycles(position)));

        prevX = x;
        prevB = b;
        prevUp = up;
        prevDown = down;
        prevLeft = left;
        prevRight = right;
    }

    // Moves the follower's pose to the selected route's start whenever the selection changes.
    private void applySelection() {
        if (turretOk) {
            turret.setPipeline(TurretSub.getPipelineForAlliance(alliance));
        }
        AutoRoutes.Route route = AutoRoutes.get(alliance, position, cycles);
        if (route != null && route != appliedRoute) {
            follower.setPose(route.start);
            follower.update();
            appliedRoute = route;
        }
    }
}
