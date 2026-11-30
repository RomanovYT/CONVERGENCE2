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
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.function.LongSupplier;

public class FrameGrabberProcessor implements VisionProcessor {
    public static final String DEFAULT_CAPTURE_DIR = "/sdcard/FIRST/java/src/captured_frames/";
    public static final long DEFAULT_CAPTURE_INTERVAL_MS = 250;
    public static final int DEFAULT_MAX_FRAMES_PER_SESSION = 3000;

    // Each frame is converted to a brand-new Tensor on the camera thread and published through
    // this volatile reference. A published Tensor is never modified or recycled afterwards, so
    // the AI thread can keep reading the one it grabbed while the next frame is being built.
    private volatile Tensor latestTensor = null;

    // ---- frame capture (for building a vision training set) ----
    // Frames are saved as lossless PNGs of exactly what the network sees (INPUT_SIZE x INPUT_SIZE),
    // into a new folder <captureDir>/<yyyyMMdd_HHmmss>/ each time recording is switched on.
    private volatile boolean isRecording = false;
    private volatile boolean newSessionNeeded = true;
    private volatile boolean singleShotRequested = false;
    private volatile long captureIntervalMs = DEFAULT_CAPTURE_INTERVAL_MS;
    private volatile int maxFramesPerSession = DEFAULT_MAX_FRAMES_PER_SESSION;
    private volatile int savedCount = 0;
    private volatile String sessionName = "";
    private File captureDir = new File(DEFAULT_CAPTURE_DIR);
    private LongSupplier clockMs = System::currentTimeMillis;
    private File sessionDir;
    private long lastSaveMs = Long.MIN_VALUE / 2;

    private final int targetWidth = NeuralNetwork.INPUT_SIZE;
    private final int targetHeight = NeuralNetwork.INPUT_SIZE;
    private Mat resizedMat;
    private byte[] pixelBuffer;

    /** Switching recording on starts a new session folder and resets the count. */
    public void setRecording(boolean recording) {
        if (recording && !this.isRecording) {
            newSessionNeeded = true;
        }
        this.isRecording = recording;
    }

    public boolean isRecording() {
        return isRecording;
    }

    /** Saves the next frame regardless of the interval, even if recording is off. */
    public void captureOneFrame() {
        singleShotRequested = true;
    }

    public void setCaptureIntervalMs(long intervalMs) {
        this.captureIntervalMs = Math.max(0, intervalMs);
    }

    public long getCaptureIntervalMs() {
        return captureIntervalMs;
    }

    public void setMaxFramesPerSession(int max) {
        this.maxFramesPerSession = max;
    }

    public int getMaxFramesPerSession() {
        return maxFramesPerSession;
    }

    /** Frames saved in the current session. */
    public int getSavedCount() {
        return savedCount;
    }

    /** Name of the current session folder, or "" if nothing has been saved yet. */
    public String getSessionName() {
        return sessionName;
    }

    /** True once the session hit its frame limit (recording switches itself off). */
    public boolean isSessionFull() {
        return savedCount >= maxFramesPerSession;
    }

    public void setCaptureDirectory(File dir) {
        this.captureDir = dir;
        this.newSessionNeeded = true;
    }

    public void setClock(LongSupplier clockMs) {
        this.clockMs = clockMs;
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

        maybeSaveFrame();

        return null;
    }

    private void maybeSaveFrame() {
        boolean single = singleShotRequested;
        boolean periodic = false;
        if (isRecording) {
            if (savedCount >= maxFramesPerSession && !newSessionNeeded) {
                isRecording = false;   // session full: stop instead of filling the storage
            } else {
                periodic = clockMs.getAsLong() - lastSaveMs >= captureIntervalMs;
            }
        }
        if (!single && !periodic) {
            return;
        }
        singleShotRequested = false;
        if (saveFrameToDisk()) {
            lastSaveMs = clockMs.getAsLong();
        }
    }

    // The Bitmap is local to this call and never shared with another thread, so it is safe to
    // recycle it here.
    private boolean saveFrameToDisk() {
        if (newSessionNeeded || sessionDir == null) {
            startSession();
        }
        if (!sessionDir.isDirectory() && !sessionDir.mkdirs()) {
            isRecording = false;   // can't create the folder: stop instead of retrying every frame
            return false;
        }
        Bitmap bitmap = Bitmap.createBitmap(targetWidth, targetHeight, Bitmap.Config.ARGB_8888);
        try {
            Utils.matToBitmap(resizedMat, bitmap);
            File file = new File(sessionDir, String.format(Locale.US, "frame_%06d.png", savedCount + 1));
            try (FileOutputStream fos = new FileOutputStream(file)) {
                bitmap.compress(Bitmap.CompressFormat.PNG, 100, fos);
                fos.flush();
            }
            savedCount++;
            return true;
        } catch (IOException e) {
            e.printStackTrace();
            isRecording = false;   // don't retry (and print) on every frame
            return false;
        } finally {
            bitmap.recycle();
        }
    }

    private void startSession() {
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date(clockMs.getAsLong()));
        File candidate = new File(captureDir, stamp);
        for (int n = 2; candidate.exists(); n++) {
            candidate = new File(captureDir, stamp + "_" + n);
        }
        sessionDir = candidate;
        sessionName = candidate.getName();
        savedCount = 0;
        newSessionNeeded = false;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
    }

    /** Latest camera frame as a network-ready tensor (INPUT_SIZE x INPUT_SIZE x 3), or null before the first frame. */
    public Tensor getLatestTensor() {
        return latestTensor;
    }
}
