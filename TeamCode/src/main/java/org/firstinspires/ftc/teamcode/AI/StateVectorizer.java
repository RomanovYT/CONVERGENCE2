package org.firstinspires.ftc.teamcode.AI;
import java.util.List;
public class StateVectorizer {
    public static final int VECTOR_SIZE = 9;
    public static Tensor buildStateTensor(
            double robotPoseX, double robotPoseY, double robotHeading,
            List<GridParser.DetectedObject> visionDetections,
            boolean intakeHasElement, double matchTimeRemainingSeconds) {
        Tensor state = new Tensor(VECTOR_SIZE, 1, 1);
        int index = 0;
        state.set(index++, 0, 0, robotPoseX / 144.0);
        state.set(index++, 0, 0, robotPoseY / 144.0);
        state.set(index++, 0, 0, (robotHeading + 180.0) / 360.0);
        GridParser.DetectedObject bestTarget = getBestTarget(visionDetections);
        if (bestTarget != null) {
            state.set(index++, 0, 0, 1.0);
            double screenX = (bestTarget.gridX + bestTarget.relativeX) / NeuralNetwork.GRID_SIZE;
            double screenY = (bestTarget.gridY + bestTarget.relativeY) / NeuralNetwork.GRID_SIZE;
            state.set(index++, 0, 0, screenX);
            state.set(index++, 0, 0, screenY);
            state.set(index++, 0, 0, bestTarget.classId / 2.0);
        } else {
            state.set(index++, 0, 0, 0.0);
            state.set(index++, 0, 0, 0.0);
            state.set(index++, 0, 0, 0.0);
            state.set(index++, 0, 0, 0.0);
        }
        state.set(index++, 0, 0, intakeHasElement ? 1.0 : 0.0);
        state.set(index++, 0, 0, matchTimeRemainingSeconds / 30.0);
        return state;
    }
    private static GridParser.DetectedObject getBestTarget(List<GridParser.DetectedObject> detections) {
        if (detections == null || detections.isEmpty()) {
            return null;
        }
        GridParser.DetectedObject best = null;
        double maxConf = -1.0;
        for (GridParser.DetectedObject obj : detections) {
            if (obj.classId != 2 && obj.confidence > maxConf) {
                maxConf = obj.confidence;
                best = obj;
            }
        }
        return best;
    }
}