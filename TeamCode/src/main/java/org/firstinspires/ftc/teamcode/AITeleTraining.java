package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

import org.firstinspires.ftc.teamcode.AI.CONVERGENCERunnable;
import org.firstinspires.ftc.teamcode.AI.DataLogger;
import org.firstinspires.ftc.teamcode.AI.FrameGrabberProcessor;
import org.firstinspires.ftc.teamcode.AI.RobotSnapshot;
import org.firstinspires.ftc.teamcode.AI.StateVectorizer;
import org.firstinspires.ftc.teamcode.AI.Tensor;

@TeleOp(name = "AI Tele Training", group = "AI Training")
public class AITeleTraining extends OpMode {
    private Follower follower;
    private Servo JustinTucker = null;
    private final ShooterSub shooter = new ShooterSub();
    private DcMotor intake;

    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);
    private TurretSub turret = new TurretSub();
    private ElementQueueSub elementQueue = new ElementQueueSub();

    private VisionPortal visionPortal;
    private FrameGrabberProcessor frameGrabber;
    private CONVERGENCERunnable convergenceRunnable;
    private Thread convergenceThread;
    private DataLogger dataLogger;
    private AIWeights.Status weights;
    private final AIInputs aiInputs = new AIInputs();
    private final ElapsedTime periodTimer = new ElapsedTime();

    private static boolean RECORDING_ENABLED = true;

    private static final String FRAME_DIR = "/sdcard/FIRST/java/src/captured_frames/";

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        shooter.init(hardwareMap);

        turret.init(hardwareMap);
        elementQueue.init(hardwareMap);

        frameGrabber = new FrameGrabberProcessor();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "webcam"))
                .addProcessor(frameGrabber)
                .build();

        convergenceRunnable = new CONVERGENCERunnable(frameGrabber);
        weights = AIWeights.loadInto(convergenceRunnable);   // the logged target features come from the vision net
        convergenceThread = new Thread(convergenceRunnable);

        dataLogger = new DataLogger();
        dataLogger.startLogging("convergence_tele_training");
    }


    @Override
    public void start() {
        // Same field-frame starting pose as PedroJoshTeleOp, so recorded poses match autonomous.
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
        periodTimer.reset();
        dataLogger.logMarker("opmode_start");
        convergenceThread.start();
    }

    @Override
    public void loop() {
        double driveInput = -gamepad1.left_stick_y;
        double strafeInput = -gamepad1.left_stick_x;
        double turnInput = -gamepad1.right_stick_x;

        ManualDrive.driveOrHold(
                follower,
                driveInput,
                strafeInput,
                turnInput
        );

        follower.update();

        double intakePower = intakeLimiter.calculate(gamepad2.right_trigger - gamepad2.left_trigger);
        if (Math.abs(intakePower) < 0.05) {
            intakePower = 0.0;
        }
        intake.setPower(intakePower);

        turret.update(gamepad2.x, gamepad2.right_stick_x);
        elementQueue.update();

        RobotSnapshot snapshot = aiInputs.read(
                follower, elementQueue,
                AIInputs.timeRemaining(AIInputs.TELEOP_PERIOD_SECONDS, periodTimer.seconds()));
        convergenceRunnable.updateRobotSensors(snapshot);

        Tensor stateTensor = StateVectorizer.buildStateTensor(
                snapshot, convergenceRunnable.getLatestState().visionDetections);
        dataLogger.logStep(stateTensor, driveInput, strafeInput, turnInput, intakePower);

        double distance = turret.getDistance();
        double targetRPM = ShooterSub.DEFAULT_TARGET_RPM;

        boolean isPollen = elementQueue.isPollenNext();
        if (distance > 0) {
            ShooterSettings settings = isPollen
                    ? ShooterSettings.getPollenSettings(distance)
                    : ShooterSettings.getNectarSettings(distance);
            targetRPM = settings.rpm;
        }


        if (gamepad2.right_bumper) {
            shooter.setRpm(targetRPM);
        } else if (gamepad2.left_bumper) {
            shooter.stop();
        }

        telemetry.addData("AI Training Status", "Recording Expert Driver Data...");
        telemetry.addData("Queue Debug", elementQueue.getDebugString());
        telemetry.addData("Target Distance (in)", "%.1f", distance);
        telemetry.addData("Next Piece", isPollen ? "Pollen" : "Nectar");
        telemetry.addData("Weights", weights.allLoaded() ? "loaded" : weights.summary());
        telemetry.addData("Target Shooter RPM", "%.0f", targetRPM);
        telemetry.update();
    }

    @Override
    public void stop() {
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
        if (dataLogger != null) {
            dataLogger.stopLogging();
        }
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
