package org.firstinspires.ftc.teamcode.AI;
import android.graphics.Bitmap;
import android.graphics.Canvas;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.android.Utils;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
public class FrameGrabberProcessor implements VisionProcessor {
    private volatile Bitmap latestFrame = null;
    private final int targetWidth = 64;
    private final int targetHeight = 64;
    private Mat resizedMat;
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
        return null;
    }
    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
    }
    public Bitmap getLatestFrame() {
        return latestFrame;
    }
}