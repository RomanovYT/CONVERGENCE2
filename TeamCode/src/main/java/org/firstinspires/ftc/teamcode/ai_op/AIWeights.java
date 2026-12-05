package org.firstinspires.ftc.teamcode.ai_op;

import org.firstinspires.ftc.teamcode.AI.CONVERGENCERunnable;

import java.io.File;
import java.io.IOException;

/**
 * Loads the trained weight files from the Control Hub into the AI networks.
 * Copy them over with:   adb push vision.cvw decision.cvw /sdcard/FIRST/weights/
 * A missing or bad file never crashes the opmode: the network keeps its untrained random weights
 * and the returned Status says what happened. Opmodes that drive the robot must check allLoaded().
 */
public final class AIWeights {
    public static final String VISION_FILE = "vision.cvw";
    public static final String DECISION_FILE = "decision.cvw";

    private static File directory = new File("/sdcard/FIRST/weights");

    private AIWeights() {}

    public static File getDirectory() {
        return directory;
    }

    public static final class Status {
        public final boolean visionLoaded;
        public final boolean decisionLoaded;
        public final String visionMessage;
        public final String decisionMessage;

        Status(boolean visionLoaded, String visionMessage, boolean decisionLoaded, String decisionMessage) {
            this.visionLoaded = visionLoaded;
            this.visionMessage = visionMessage;
            this.decisionLoaded = decisionLoaded;
            this.decisionMessage = decisionMessage;
        }

        public boolean allLoaded() {
            return visionLoaded && decisionLoaded;
        }

        public String summary() {
            return "vision: " + visionMessage + " | decision: " + decisionMessage;
        }
    }

    private interface Loader {
        void load(File file) throws IOException;
    }

    public static Status loadInto(CONVERGENCERunnable runnable) {
        return loadInto(runnable, directory);
    }

    public static Status loadInto(CONVERGENCERunnable runnable, File dir) {
        String[] visionResult = attempt(new File(dir, VISION_FILE), runnable::loadVisionWeights);
        String[] decisionResult = attempt(new File(dir, DECISION_FILE), runnable::loadDecisionWeights);
        return new Status("loaded".equals(visionResult[0]), visionResult[1],
                "loaded".equals(decisionResult[0]), decisionResult[1]);
    }

    // returns {"loaded"|"missing"|"failed", message}
    private static String[] attempt(File file, Loader loader) {
        f1: if (!file.isFile()) {
            return new String[]{"missing", "NOT FOUND (" + file.getPath() + "), using untrained random weights"};
        }
        try {
            loader.load(file);
            return new String[]{"loaded", "loaded"};
        } catch (IOException | RuntimeException | OutOfMemoryError e) {
            return new String[]{"failed", "FAILED to load " + file.getName() + ": " + e.getMessage() + " (untrained random weights)"};
        }
    }
}
