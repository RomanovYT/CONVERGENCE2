package org.firstinspires.ftc.teamcode.ai_op;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.AI.CONVERGENCERunnable;
import org.firstinspires.ftc.teamcode.AI.CurrentGameState;
import org.firstinspires.ftc.teamcode.AI.FrameGrabberProcessor;
import org.firstinspires.ftc.teamcode.AI.RobotSnapshot;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.VisionPortal;

import org.firstinspires.ftc.teamcode.subsystems.ElementQueueSub;
import org.firstinspires.ftc.teamcode.autonomous.AllianceStartSelector;

@TeleOp(name = "AI TeleOp", group = "AITests")
public class AITele extends LinearOpMode {
    private VisionPortal visionPortal;
    private FrameGrabberProcessor frameGrabber;
    private CONVERGENCERunnable convergenceRunnable;
    private Thread convergenceThread;
    private Follower follower;
    private final ElementQueueSub elementQueue = new ElementQueueSub();
    private boolean sensorsOk = false;
    private final AIInputs aiInputs = new AIInputs();
    private final ElapsedTime periodTimer = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {
        // Live pose and intake status come from the same sources as the other AI opmodes.
        follower = Constants.create(hardwareMap);
        try {
            elementQueue.init(hardwareMap);
            sensorsOk = true;
        } catch (RuntimeException e) {
            sensorsOk = false;
        }

        frameGrabber = new FrameGrabberProcessor();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "webcam"))
                .addProcessor(frameGrabber)
                .build();
        convergenceRunnable = new CONVERGENCERunnable(frameGrabber);
        AIWeights.Status weights = AIWeights.loadInto(convergenceRunnable);
        convergenceThread = new Thread(convergenceRunnable);

        AllianceStartSelector selector = AllianceStartSelector.forTeleOp();
        while (!isStarted() && !isStopRequested()) {
            selector.update(gamepad1);
            selector.addTelemetry(telemetry);
            telemetry.addData("Weights", weights.summary());
            telemetry.update();
        }
        if (isStopRequested()) {
            visionPortal.close();
            return;
        }

        follower.setPose(selector.getStartPose());
        follower.update();
        periodTimer.reset();

        convergenceThread.start();

        while (opModeIsActive()) {
            follower.update();
            if (sensorsOk) {
                elementQueue.update();
            }
            RobotSnapshot snapshot = aiInputs.read(
                    follower, sensorsOk ? elementQueue : null,
                    AIInputs.timeRemaining(AIInputs.TELEOP_PERIOD_SECONDS, periodTimer.seconds()),
                    selector.getAlliance());
            convergenceRunnable.updateRobotSensors(snapshot);

            CurrentGameState state = convergenceRunnable.getLatestState();

            telemetry.addData("AI inputs", "x=%.1f y=%.1f h=%.0f  v=%.0f/%.0f in/s  t-left=%.0fs  intake=%s",
                    snapshot.x, snapshot.y, snapshot.headingDegrees,
                    snapshot.forwardVelocity, snapshot.leftVelocity, snapshot.timeRemainingSeconds,
                    sensorsOk ? String.format("%.0f%% full", snapshot.intakeFill * 100) : "NO SENSORS (reporting empty)");
            telemetry.addData("Weights", weights.allLoaded() ? "loaded" : weights.summary());
            telemetry.addData("AI Has Target", state.hasValidTarget);
            telemetry.addData("AI decision", "%s (%.0f%%)   fire %.0f%%",
                    state.decision.action, state.decision.confidence() * 100, state.decision.fireProbability * 100);
            telemetry.update();
        }

        convergenceRunnable.stop();
        convergenceThread.join();
        visionPortal.close();
    }
}
