package org.firstinspires.ftc.teamcode.AI;
import java.util.ArrayList;
import java.util.List;
public class CONVERGENCERunnable implements Runnable {
    private final NeuralNetwork visionNetwork;
    private final FrameGrabberProcessor frameGrabber;
    private final DecisionNetwork decisionNetwork;
    private volatile CurrentGameState latestState = CurrentGameState.empty();
    private volatile boolean isRunning = true;
    private volatile List<GridParser.DetectedObject> latestDetections = new ArrayList<>();
    // One reference, swapped atomically, so the AI thread never sees a half-updated state.
    private volatile RobotSnapshot robot = RobotSnapshot.empty();
    public CONVERGENCERunnable(FrameGrabberProcessor frameGrabber) {
        this.visionNetwork = new NeuralNetwork();
        this.frameGrabber = frameGrabber;
        this.decisionNetwork = new DecisionNetwork();
    }
    /** Load trained vision weights. Call before the thread starts. Throws (network unchanged) if the file is bad. */
    public void loadVisionWeights(java.io.File file) throws java.io.IOException {
        visionNetwork.loadWeights(file);
    }

    /** Load trained decision weights. Call before the thread starts. Throws (network unchanged) if the file is bad. */
    public void loadDecisionWeights(java.io.File file) throws java.io.IOException {
        decisionNetwork.loadWeights(file);
    }

    public void updateRobotSensors(RobotSnapshot snapshot) {
        this.robot = snapshot;
    }
    @Override
    public void run() {
        while (isRunning && !Thread.currentThread().isInterrupted()) {
            Tensor imageTensor = frameGrabber.getLatestTensor();
            if (imageTensor != null) {
                Tensor visionOutput = visionNetwork.forward(imageTensor);
                List<GridParser.DetectedObject> detections = GridParser.parseGridOutput(visionOutput, 0.75);
                Tensor stateVector = StateVectorizer.buildStateTensor(robot, detections);
                Tensor actions = decisionNetwork.forward(stateVector);
                StrategicDecision decision = DecisionNetwork.toDecision(actions);
                latestState = new CurrentGameState(
                        detections,
                        actions.get(0, 0, 0),
                        actions.get(1, 0, 0),
                        actions.get(2, 0, 0),
                        actions.get(3, 0, 0),
                        decision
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
