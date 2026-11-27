package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

import org.firstinspires.ftc.teamcode.AI.CONVERGENCERunnable;
import org.firstinspires.ftc.teamcode.AI.DataLogger;
import org.firstinspires.ftc.teamcode.AI.FrameGrabberProcessor;
import org.firstinspires.ftc.teamcode.AI.StateVectorizer;
import org.firstinspires.ftc.teamcode.AI.Tensor;

@TeleOp(name = "AI Tele Training", group = "AI Training")
public class AITeleTraining extends OpMode {
    private Follower follower;
    private Servo JustinTucker = null;
    private DcMotorEx shooter;
    private DcMotor intake;

    private static final double TICKS_PER_REV = 28.0;
    private static final double SHOOTER_TARGET_RPM = 3900.0;
    private static final double SHOOTER_TARGET_TPS = (SHOOTER_TARGET_RPM * TICKS_PER_REV) / 60.0;

    private static final double SHOOTER_KP = 36;
    private static final double SHOOTER_KI = 0.0;
    private static final double SHOOTER_KD = 2.0;
    private static final double TPS_LOW = 280.0;
    private static final double KF_LOW = 20.83;
    private static final double TPS_HIGH = (5000.0 * TICKS_PER_REV) / 60.0;
    private static final double KF_HIGH = 12.68;
    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);
    private TurretSub turret = new TurretSub();
    private ElementQueueSub elementQueue = new ElementQueueSub();

    private VisionPortal visionPortal;
    private FrameGrabberProcessor frameGrabber;
    private CONVERGENCERunnable convergenceRunnable;
    private Thread convergenceThread;
    private DataLogger dataLogger;

    private static boolean RECORDING_ENABLED = true;

    private static final String FRAME_DIR = "/sdcard/FIRST/java/src/captured_frames/";

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        configureShooter();

        turret.init(hardwareMap);
        elementQueue.init(hardwareMap);

        frameGrabber = new FrameGrabberProcessor();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "webcam"))
                .addProcessor(frameGrabber)
                .build();

        convergenceRunnable = new CONVERGENCERunnable(frameGrabber);
        convergenceThread = new Thread(convergenceRunnable);

        dataLogger = new DataLogger();
        dataLogger.startLogging("convergence_tele_training");
    }

    private void configureShooter() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        double kV = (KF_HIGH * TPS_HIGH - KF_LOW * TPS_LOW) / (TPS_HIGH - TPS_LOW);
        double kS = (KF_LOW - kV) * TPS_LOW;
        double dynamicKF = kV + (kS / SHOOTER_TARGET_TPS);

        shooter.setVelocityPIDFCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, dynamicKF);
    }

    @Override
    public void start() {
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

        double currentX = follower.pose().x();
        double currentY = follower.pose().y();
        double currentHeading = Math.toDegrees(follower.pose().heading());
        boolean isIntakeFull = elementQueue.isPollenNext();

        convergenceRunnable.updateRobotSensors(
                currentX, currentY, currentHeading,
                isIntakeFull, getRuntime()
        );

        Tensor stateTensor = StateVectorizer.buildStateTensor(
                currentX, currentY, currentHeading,
                convergenceRunnable.getLatestState().visionDetections,
                isIntakeFull, getRuntime()
        );
        dataLogger.logStep(stateTensor, driveInput, strafeInput, turnInput, intakePower);

        double distance = turret.getDistance();
        double targetRPM = SHOOTER_TARGET_RPM;

        boolean isPollen = elementQueue.isPollenNext();
        if (distance > 0) {
            ShooterSettings settings = isPollen
                    ? ShooterSettings.getPollenSettings(distance)
                    : ShooterSettings.getNectarSettings(distance);
            targetRPM = settings.rpm;
        }

        double targetTPS = (targetRPM * TICKS_PER_REV) / 60.0;

        if (gamepad2.right_bumper) {
            shooter.setVelocity(targetTPS);
        } else if (gamepad2.left_bumper) {
            shooter.setVelocity(0.0);
        }

        telemetry.addData("AI Training Status", "Recording Expert Driver Data...");
        telemetry.addData("Queue Debug", elementQueue.getDebugString());
        telemetry.addData("Target Distance (in)", "%.1f", distance);
        telemetry.addData("Next Piece", isPollen ? "Pollen" : "Nectar");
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
