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
    // Each frame is converted to a brand-new Tensor on the camera thread and published through
    // this volatile reference. A published Tensor is never modified or recycled afterwards, so
    // the AI thread can keep reading the one it grabbed while the next frame is being built.
    private volatile Tensor latestTensor = null;
    private volatile boolean isRecording = false;
    private long frameCounter = 0;

    private final int targetWidth = NeuralNetwork.INPUT_SIZE;
    private final int targetHeight = NeuralNetwork.INPUT_SIZE;
    private Mat resizedMat;
    private byte[] pixelBuffer;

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

        int channels = resizedMat.channels();
        if (channels < 3) {
            return null;
        }

        int needed = targetWidth * targetHeight * channels;
        if (pixelBuffer == null || pixelBuffer.length != needed) {
            pixelBuffer = new byte[needed];
        }
        resizedMat.get(0, 0, pixelBuffer);

        // Mat channel order is R, G, B (, A), the same order the old Bitmap path produced.
        Tensor tensor = new Tensor(targetHeight, targetWidth, 3);
        int i = 0;
        for (int y = 0; y < targetHeight; y++) {
            for (int x = 0; x < targetWidth; x++) {
                tensor.set(y, x, 0, (pixelBuffer[i] & 0xFF) / 255.0);
                tensor.set(y, x, 1, (pixelBuffer[i + 1] & 0xFF) / 255.0);
                tensor.set(y, x, 2, (pixelBuffer[i + 2] & 0xFF) / 255.0);
                i += channels;
            }
        }
        latestTensor = tensor;

        if (isRecording) {
            saveFrameToDisk();
        }

        return null;
    }

    // The Bitmap used for saving is local to this call and never shared with another thread,
    // so it is safe to recycle it here.
    private void saveFrameToDisk() {
        Bitmap bitmap = Bitmap.createBitmap(targetWidth, targetHeight, Bitmap.Config.ARGB_8888);
        try {
            Utils.matToBitmap(resizedMat, bitmap);

            File dir = new File("/sdcard/FIRST/java/src/captured_frames/");
            if (!dir.exists()) {
                dir.mkdirs();
            }

            File file = new File(dir, "frame_" + System.currentTimeMillis() + "_" + (frameCounter++) + ".jpg");
            try (FileOutputStream fos = new FileOutputStream(file)) {
                bitmap.compress(Bitmap.CompressFormat.JPEG, 80, fos);
                fos.flush();
            }
        } catch (IOException e) {
            e.printStackTrace();
        } finally {
            bitmap.recycle();
        }
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
    }

    /** Latest camera frame as a network-ready tensor (INPUT_SIZE x INPUT_SIZE x 3), or null before the first frame. */
    public Tensor getLatestTensor() {
        return latestTensor;
    }
}
