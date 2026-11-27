package org.firstinspires.ftc.teamcode.AI;

import java.util.List;
import java.util.ArrayList;
public class GridParser {
    public static class DetectedObject {
        public int gridX, gridY;
        public double confidence;
        public double relativeX, relativeY;
        public int classId;
        public DetectedObject(int gridX, int gridY, double confidence, double relativeX, double relativeY, int classId) {
            this.gridX = gridX;
            this.gridY = gridY;
            this.confidence = confidence;
            this.relativeX = relativeX;
            this.relativeY = relativeY;
            this.classId = classId;
        }
    }
    public static List<DetectedObject> parseGridOutput(Tensor outputVector, double confidenceThreshold) {
        List<DetectedObject> detections = new ArrayList<>();
        int index = 0;
        for (int gy = 0; gy < NeuralNetwork.GRID_SIZE; gy++) {
            for (int gx = 0; gx < NeuralNetwork.GRID_SIZE; gx++) {
                double objectness = outputVector.get(index++, 0, 0);
                if (objectness > confidenceThreshold) {
                    double relX = outputVector.get(index++, 0, 0);
                    double relY = outputVector.get(index++, 0, 0);
                    int bestClass = 0;
                    double maxClassProb = -1.0;
                    for (int c = 0; c < 3; c++) {
                        double classProb = outputVector.get(index + c, 0, 0);
                        if (classProb > maxClassProb) {
                            maxClassProb = classProb;
                            bestClass = c;
                        }
                    }
                    index += 3;
                    detections.add(new DetectedObject(gx, gy, objectness, relX, relY, bestClass));
                } else {
                    index += (NeuralNetwork.VALUES_PER_CELL - 1);
                }
            }
        }
        return detections;
    }
}