package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.AI.CONVERGENCERunnable;
import org.firstinspires.ftc.teamcode.AI.CurrentGameState;
import org.firstinspires.ftc.teamcode.AI.DataLogger;
import org.firstinspires.ftc.teamcode.AI.FrameGrabberProcessor;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AI Auto Test")
public class AIAutoTest extends OpMode {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(56.6231, 8.8308, 90);

    private DcMotorEx shooter;
    private DcMotor intake;

    private FrameGrabberProcessor frameGrabber;
    private CONVERGENCERunnable convergenceRunnable;
    private Thread convergenceThread;
    private DataLogger dataLogger;

    private static final double TICKS_PER_REV = 28.0;
    private static final double SHOOTER_TARGET_RPM = 3900;
    private static final double SHOOTER_TARGET_TPS = (SHOOTER_TARGET_RPM * TICKS_PER_REV) / 60.0;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frameGrabber = new FrameGrabberProcessor();

        convergenceRunnable = new CONVERGENCERunnable(frameGrabber);
        convergenceThread = new Thread(convergenceRunnable);

        dataLogger = new DataLogger();
        dataLogger.startLogging("convergence_auto_log");
    }

    @Override
    public void start() {
        convergenceThread.start();
    }

    @Override
    public void loop() {
        follower.update();

        double currentX = follower.pose().x();
        double currentY = follower.pose().y();
        double currentHeading = Math.toDegrees(follower.pose().heading());
        boolean isIntakeFull = false;

        convergenceRunnable.updateRobotSensors(
                currentX, currentY, currentHeading, isIntakeFull, getRuntime()
        );

        CurrentGameState aiState = convergenceRunnable.getLatestState();

        if (aiState.hasValidTarget) {
            ManualDrive.driveOrHold(
                    follower,
                    aiState.drivePower,
                    aiState.strafePower,
                    aiState.turnPower
            );
            intake.setPower(aiState.intakePower);
        }

        telemetry.addData("AI Has Target", aiState.hasValidTarget);
        telemetry.addData("AI Drive Power", "%.2f", aiState.drivePower);
        telemetry.addData("X", currentX);
        telemetry.addData("Y", currentY);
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
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
