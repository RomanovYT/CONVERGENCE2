package org.firstinspires.ftc.teamcode.ai_op;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.AI.FrameGrabberProcessor;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.VisionPortal;

/**
 * Collects camera frames for the vision network's training set. Drive around and place elements in
 * varied conditions; each frame is saved as a lossless 64x64 PNG (exactly what the network sees)
 * into a new folder under /sdcard/FIRST/java/src/captured_frames/ every time recording starts.
 *
 *   gamepad1 sticks  drive            A  start / stop recording
 *   B                save one frame   D-pad up / down  save interval (shorter / longer)
 */
@TeleOp(name = "AI Frame Capture", group = "AI Training")
public class AIFrameCapture extends OpMode {
    private static final long[] INTERVALS_MS = {100, 250, 500, 1000};

    private Follower follower;
    private VisionPortal visionPortal;
    private FrameGrabberProcessor frameGrabber;
    private int intervalIndex = 1;   // 250 ms
    private boolean prevA, prevB, prevUp, prevDown;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        frameGrabber = new FrameGrabberProcessor();
        frameGrabber.setCaptureIntervalMs(INTERVALS_MS[intervalIndex]);
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "webcam"))
                .addProcessor(frameGrabber)
                .build();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Frame capture: A = record on/off, B = one frame, D-pad up/down = interval");
        telemetry.addLine("Vary lighting, distance, angle, partly hidden elements, backgrounds, other robots.");
        telemetry.update();
    }

    @Override
    public void loop() {
        ManualDrive.driveOrHold(follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        follower.update();

        if (gamepad1.a && !prevA) {
            frameGrabber.setRecording(!frameGrabber.isRecording());
        }
        if (gamepad1.b && !prevB) {
            frameGrabber.captureOneFrame();
        }
        if (gamepad1.dpad_up && !prevUp && intervalIndex > 0) {
            intervalIndex--;
            frameGrabber.setCaptureIntervalMs(INTERVALS_MS[intervalIndex]);
        }
        if (gamepad1.dpad_down && !prevDown && intervalIndex < INTERVALS_MS.length - 1) {
            intervalIndex++;
            frameGrabber.setCaptureIntervalMs(INTERVALS_MS[intervalIndex]);
        }
        prevA = gamepad1.a;
        prevB = gamepad1.b;
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;

        telemetry.addData("Recording", frameGrabber.isRecording() ? "ON" : (frameGrabber.isSessionFull() ? "OFF (session full)" : "OFF"));
        telemetry.addData("Frames this session", "%d / %d", frameGrabber.getSavedCount(), frameGrabber.getMaxFramesPerSession());
        telemetry.addData("Folder", frameGrabber.getSessionName().isEmpty() ? "(none yet)" : frameGrabber.getSessionName());
        telemetry.addData("Save interval", "%d ms", frameGrabber.getCaptureIntervalMs());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (frameGrabber != null) {
            frameGrabber.setRecording(false);
        }
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
