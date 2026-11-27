package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.AI.CONVERGENCERunnable;
import org.firstinspires.ftc.teamcode.AI.CurrentGameState;
import org.firstinspires.ftc.teamcode.AI.FrameGrabberProcessor;
import org.firstinspires.ftc.vision.VisionPortal;

@TeleOp(name = "AI TeleOp", group = "AITests")
public class AITele extends LinearOpMode {
    private VisionPortal visionPortal;
    private FrameGrabberProcessor frameGrabber;
    private CONVERGENCERunnable convergenceRunnable;
    private Thread convergenceThread;

    @Override
    public void runOpMode() throws InterruptedException {
        frameGrabber = new FrameGrabberProcessor();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "webcam"))
                .addProcessor(frameGrabber)
                .build();
        convergenceRunnable = new CONVERGENCERunnable(frameGrabber);
        convergenceThread = new Thread(convergenceRunnable);

        waitForStart();

        convergenceThread.start();

        while (opModeIsActive()) {
            convergenceRunnable.updateRobotSensors(
                    0.0, 0.0, 0.0,
                    false,
                    getRuntime()
            );

            CurrentGameState state = convergenceRunnable.getLatestState();

            telemetry.addData("AI Has Target", state.hasValidTarget);
            telemetry.addData("AI Drive Power", "%.2f", state.drivePower);
            telemetry.update();
        }

        convergenceRunnable.stop();
        convergenceThread.join();
        visionPortal.close();
    }
}
