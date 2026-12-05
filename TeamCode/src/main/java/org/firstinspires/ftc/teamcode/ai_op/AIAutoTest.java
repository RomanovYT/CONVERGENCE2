package org.firstinspires.ftc.teamcode.ai_op;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

import org.firstinspires.ftc.teamcode.AI.CONVERGENCERunnable;
import org.firstinspires.ftc.teamcode.AI.CurrentGameState;
import org.firstinspires.ftc.teamcode.AI.DecisionGovernor;
import org.firstinspires.ftc.teamcode.AI.FrameGrabberProcessor;
import org.firstinspires.ftc.teamcode.AI.RobotSnapshot;
import org.firstinspires.ftc.teamcode.AI.StrategicDecision;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSub;
import org.firstinspires.ftc.teamcode.subsystems.TurretSub;
import org.firstinspires.ftc.teamcode.subsystems.ElementQueueSub;
import org.firstinspires.ftc.teamcode.autonomous.AllianceStartSelector;
import org.firstinspires.ftc.teamcode.autonomous.AutoRoutes;
import org.firstinspires.ftc.teamcode.autonomous.AutoAim;
import org.firstinspires.ftc.teamcode.autonomous.Relocalizer;
import org.firstinspires.ftc.teamcode.autonomous.SensorWaits;
import org.firstinspires.ftc.teamcode.autonomous.StrategyExecutor;
import org.firstinspires.ftc.teamcode.autonomous.AutoContext;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

/**
 * Supervised test of the strategic AI: the decision network chooses where to go and when to
 * fire, and PedroPathing does the driving (StrategyExecutor). The AI never touches the sticks.
 *
 * Init (gamepad1): D-pad left/right = Blue/Red, D-pad up/down = start position (see
 * AllianceStartSelector). Place the robot at the pose shown.
 * Run: gamepad1 B = kill switch (holds position and stops the shooter/intake).
 */
@Autonomous(name = "AI Auto Test")
public class AIAutoTest extends OpMode {
    private Follower follower;
    private final ShooterSub shooter = new ShooterSub();
    private final TurretSub turret = new TurretSub();
    private boolean turretOk = false;
    private DcMotor intake;

    private VisionPortal visionPortal;
    private FrameGrabberProcessor frameGrabber;
    private final ElementQueueSub elementQueue = new ElementQueueSub();
    private boolean sensorsOk = false;
    private CONVERGENCERunnable convergenceRunnable;
    private Thread convergenceThread;

    private final AllianceStartSelector selector = new AllianceStartSelector(
            AutoRoutes.Alliance.RED, AllianceStartSelector.StartOption.SHOOT_A);
    private AutoRoutes.Alliance alliance = AutoRoutes.Alliance.RED;
    private com.pedropathing.math.Pose appliedStart = null;
    private AutoAim aim;
    private Relocalizer relocalizer;
    private SensorWaits waits;
    private StrategyExecutor executor;
    private final DecisionGovernor governor = new DecisionGovernor();

    // ---- Safety (this opmode is for supervised testing) ----
    private static final double MAX_RUN_SECONDS = 30.0;   // total AI runtime
    private AISafetyGuard safety;
    private AIWeights.Status weights;
    // The AI decides where the robot goes, so untrained (random) networks must never be allowed to.
    private static final boolean REQUIRE_WEIGHTS_TO_DRIVE = true;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime periodTimer = new ElapsedTime();
    private final AIInputs aiInputs = new AIInputs();

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.init(hardwareMap);

        frameGrabber = new FrameGrabberProcessor();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "webcam"))
                .addProcessor(frameGrabber)
                .build();

        convergenceRunnable = new CONVERGENCERunnable(frameGrabber);
        weights = AIWeights.loadInto(convergenceRunnable);
        convergenceThread = new Thread(convergenceRunnable);

        // Without the intake/chamber sensors the AI is told "no element" instead of the opmode failing.
        try {
            elementQueue.init(hardwareMap);
            sensorsOk = true;
        } catch (RuntimeException e) {
            sensorsOk = false;
        }
        // Without the Limelight there is no auto-aim, and shots use the default RPM.
        try {
            turret.init(hardwareMap);
            turretOk = true;
        } catch (RuntimeException e) {
            turretOk = false;
        }

        // Pace limit and kill switch. The action timer is unused: paths legitimately take a while.
        safety = new AISafetyGuard(MAX_RUN_SECONDS, MAX_RUN_SECONDS, 1.0, 1.0, 1.0, 1.0);

        applyStart();
    }

    @Override
    public void init_loop() {
        selector.update(gamepad1);
        applyStart();
        selector.addTelemetry(telemetry);
        telemetry.addData("Weights", weights.summary());
        telemetry.addData("Driving", (weights.allLoaded() || !REQUIRE_WEIGHTS_TO_DRIVE)
                ? "enabled" : "DISABLED until both weight files load");
        telemetry.update();
    }

    @Override
    public void start() {
        alliance = selector.getAlliance();
        aim = new AutoAim(turretOk ? turret : null, shooter, sensorsOk ? elementQueue : null);
        waits = new SensorWaits(shooter, sensorsOk ? elementQueue : null, aim::isAimedOrBlind);
        relocalizer = new Relocalizer(alliance, follower, turretOk ? turret::getRangeToTag : null, aim::isAimed);
        executor = new StrategyExecutor(
                new AutoContext(follower, shooter, intake, waits, aim, relocalizer), alliance);
        executor.setGovernor(governor);

        loopTimer.reset();
        periodTimer.reset();
        convergenceThread.start();
    }

    @Override
    public void loop() {
        follower.update();
        if (sensorsOk) {
            elementQueue.update();
        }
        aim.update();

        double timeRemaining = AIInputs.timeRemaining(AIInputs.AUTO_PERIOD_SECONDS, periodTimer.seconds());
        RobotSnapshot snapshot = aiInputs.read(follower, sensorsOk ? elementQueue : null, timeRemaining, alliance);
        convergenceRunnable.updateRobotSensors(snapshot);
        CurrentGameState aiState = convergenceRunnable.getLatestState();
        StrategicDecision decision = aiState.decision;

        double dt = loopTimer.seconds();
        loopTimer.reset();

        // Kill switch: gamepad1 B. Trips are latched until the opmode is restarted.
        safety.update(dt, gamepad1.b, convergenceThread.isAlive(), false);
        if (REQUIRE_WEIGHTS_TO_DRIVE && !weights.allLoaded()) {
            safety.forceTrip("Trained weights not loaded (see Weights line)");
        }

        DecisionGovernor.Output choice = null;
        if (safety.isTripped()) {
            convergenceRunnable.stop();
            executor.cancelAll();   // stop the shooter and intake, hold position
        } else {
            choice = governor.update((long) (periodTimer.seconds() * 1000.0), decision);
            executor.update(snapshot, aiState.visionDetections, choice);
            Scheduler.execute();
        }

        telemetry.addData("Weights", weights.allLoaded() ? "loaded" : weights.summary());
        telemetry.addData("Safety", safety.isTripped()
                ? "TRIPPED: " + safety.getTripReason()
                : "OK (B = kill)");
        telemetry.addData("AI inputs", "x=%.1f y=%.1f h=%.0f  v=%.0f/%.0f in/s  t-left=%.0fs  intake=%s",
                snapshot.x, snapshot.y, snapshot.headingDegrees,
                snapshot.forwardVelocity, snapshot.leftVelocity, snapshot.timeRemainingSeconds,
                sensorsOk ? String.format("%.0f%% full", snapshot.intakeFill * 100) : "NO SENSORS (reporting empty)");
        telemetry.addData("AI decision", "%s (%.0f%%)   fire %.0f%%",
                decision.action, decision.confidence() * 100, decision.fireProbability * 100);
        telemetry.addData("Acting on", choice == null ? "-" : choice.action + (choice.fire ? "  + FIRE requested" : ""));
        telemetry.addData("Executor", executor.getStatus());
        if (aim.isAvailable()) {
            telemetry.addData("Aim", "%s  dist=%.1f in  shot RPM=%.0f",
                    aim.isAimed() ? "ON TARGET" : "searching/off", aim.getLastDistance(), aim.getLastRpm());
        }
        telemetry.addLine(relocalizer.getResult());
        for (String result : waits.getResults()) {
            telemetry.addLine(result);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (executor != null) {
            executor.cancelAll();
        } else if (intake != null) {
            intake.setPower(0.0);
        }
        if (convergenceRunnable != null) {
            convergenceRunnable.stop();
        }
        if (convergenceThread != null) {
            try {
                convergenceThread.join();
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
        if (visionPortal != null) {
            visionPortal.close();
        }
        OpModeStorage.autonomousEndPose = follower.pose();
        OpModeStorage.alliance = alliance;
    }

    // Moves the follower to the selected start pose whenever the selection changes.
    private void applyStart() {
        com.pedropathing.math.Pose start = selector.getStartPose();
        if (start != appliedStart) {
            follower.setPose(start);
            follower.update();
            appliedStart = start;
        }
    }
}
