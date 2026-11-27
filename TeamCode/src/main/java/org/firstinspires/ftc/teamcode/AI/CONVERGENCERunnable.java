package org.firstinspires.ftc.teamcode.AI;
import android.graphics.Bitmap;
import java.util.ArrayList;
import java.util.List;
public class CONVERGENCERunnable implements Runnable {
    private final NeuralNetwork visionNetwork;
    private final FrameGrabberProcessor frameGrabber;
    private final DecisionNetwork decisionNetwork;
    private volatile CurrentGameState latestState = CurrentGameState.empty();
    private volatile boolean isRunning = true;
    private volatile List<GridParser.DetectedObject> latestDetections = new ArrayList<>();
    private volatile double currentRobotX = 0.0;
    private volatile double currentRobotY = 0.0;
    private volatile double currentRobotHeading = 0.0;
    private volatile boolean isIntakeFull = false;
    private volatile double matchTimeRemaining = 30.0;
    public CONVERGENCERunnable(FrameGrabberProcessor frameGrabber) {
        this.visionNetwork = new NeuralNetwork();
        this.frameGrabber = frameGrabber;
        this.decisionNetwork = new DecisionNetwork();
    }
    public void updateRobotSensors(double x, double y, double heading, boolean intake, double time) {
        this.currentRobotX = x;
        this.currentRobotY = y;
        this.currentRobotHeading = heading;
        this.isIntakeFull = intake;
        this.matchTimeRemaining = time;
    }
    @Override
    public void run() {
        while (isRunning && !Thread.currentThread().isInterrupted()) {
            Bitmap currentFrame = frameGrabber.getLatestFrame();
            if (currentFrame != null) {
                Tensor imageTensor = AndroidTensorLoader.bitmapToTensor(currentFrame);
                Tensor visionOutput = visionNetwork.forward(imageTensor);
                List<GridParser.DetectedObject> detections = GridParser.parseGridOutput(visionOutput, 0.75);
                Tensor stateVector = StateVectorizer.buildStateTensor(
                        currentRobotX, currentRobotY, currentRobotHeading,
                        detections, isIntakeFull, matchTimeRemaining
                );
                Tensor actions = decisionNetwork.forward(stateVector);
                latestState = new CurrentGameState(
                        detections,
                        actions.get(0, 0, 0),
                        actions.get(1, 0, 0),
                        actions.get(2, 0, 0),
                        actions.get(3, 0, 0)
                );
                try {
                    Thread.sleep(5);
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                }
            } else {
                try {
                    Thread.sleep(10);
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                }
            }
        }
    }
    public CurrentGameState getLatestState() {
        return latestState;
    }
    public void stop() {
        isRunning = false;
    }
}