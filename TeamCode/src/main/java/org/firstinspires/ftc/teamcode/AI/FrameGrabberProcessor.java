package org.firstinspires.ftc.teamcode.AI;

import android.graphics.Bitmap;
import android.graphics.Canvas;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.android.Utils;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;

public class FrameGrabberProcessor implements VisionProcessor {
    private volatile Bitmap latestFrame = null;
    private boolean isRecording = false;
    private long frameCounter = 0;

    private final int targetWidth = 64;
    private final int targetHeight = 64;
    private Mat resizedMat;

    public void setRecording(boolean recording) {
        this.isRecording = recording;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        resizedMat = new Mat();
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (frame == null || frame.empty()) {
            return null;
        }
        Imgproc.resize(frame, resizedMat, new Size(targetWidth, targetHeight));
        Bitmap bitmap = Bitmap.createBitmap(targetWidth, targetHeight, Bitmap.Config.ARGB_8888);
        Utils.matToBitmap(resizedMat, bitmap);

        Bitmap previousFrame = latestFrame;
        latestFrame = bitmap;
        if (previousFrame != null && !previousFrame.isRecycled()) {
            previousFrame.recycle();
        }

        if (isRecording) {
            saveFrameToDisk(latestFrame);
        }

        return null;
    }

    public void saveFrameToDisk(Bitmap bitmap) {
        try {
            File dir = new File("/sdcard/FIRST/java/src/captured_frames/");
            if (!dir.exists()) {
                dir.mkdirs();
            }

            File file = new File(dir, "frame_" + System.currentTimeMillis() + "_" + (frameCounter++) + ".jpg");
            FileOutputStream fos = new FileOutputStream(file);
            bitmap.compress(Bitmap.CompressFormat.JPEG, 80, fos);
            fos.flush();
            fos.close();
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
    }

    public Bitmap getLatestFrame() {
        return latestFrame;
    }
}
