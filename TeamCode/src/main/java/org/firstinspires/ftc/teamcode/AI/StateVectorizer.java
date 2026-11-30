package org.firstinspires.ftc.teamcode.AI;
import java.util.ArrayList;
import java.util.List;
public class StateVectorizer {
    public static final int MAX_TARGETS = 3;
    public static final double FIELD_SIZE_INCHES = 144.0;
    public static final double MAX_SPEED_IN_PER_S = 60.0;
    public static final double MAX_ANGULAR_DEG_PER_S = 360.0;
    public static final double MAX_TIME_SECONDS = 120.0;

    // Column names, in vector order. Also the CSV header, so a data file records its own layout.
    public static final String[] FEATURE_NAMES = buildFeatureNames();
    public static final int VECTOR_SIZE = FEATURE_NAMES.length;

    private static String[] buildFeatureNames() {
        List<String> names = new ArrayList<>();
        names.add("pose_x");
        names.add("pose_y");
        names.add("heading_sin");
        names.add("heading_cos");
        names.add("vel_forward");
        names.add("vel_left");
        names.add("vel_angular");
        for (int k = 1; k <= MAX_TARGETS; k++) {
            names.add("target" + k + "_present");
            names.add("target" + k + "_x");
            names.add("target" + k + "_y");
            names.add("target" + k + "_class");
        }
        names.add("intake_fill");
        names.add("time_remaining");
        names.add("alliance_blue");
        return names.toArray(new String[0]);
    }

    public static Tensor buildStateTensor(RobotSnapshot robot, List<GridParser.DetectedObject> visionDetections) {
        Tensor state = new Tensor(VECTOR_SIZE, 1, 1);
        int index = 0;
        double headingRadians = Math.toRadians(robot.headingDegrees);
        state.set(index++, 0, 0, robot.x / FIELD_SIZE_INCHES);
        state.set(index++, 0, 0, robot.y / FIELD_SIZE_INCHES);
        // sin/cos instead of a raw angle: no jump where the heading wraps around.
        state.set(index++, 0, 0, Math.sin(headingRadians));
        state.set(index++, 0, 0, Math.cos(headingRadians));
        state.set(index++, 0, 0, clamp(robot.forwardVelocity / MAX_SPEED_IN_PER_S, -1.0, 1.0));
        state.set(index++, 0, 0, clamp(robot.leftVelocity / MAX_SPEED_IN_PER_S, -1.0, 1.0));
        state.set(index++, 0, 0, clamp(robot.angularVelocity / MAX_ANGULAR_DEG_PER_S, -1.0, 1.0));

        List<GridParser.DetectedObject> targets = getTopTargets(visionDetections);
        for (int k = 0; k < MAX_TARGETS; k++) {
            if (k < targets.size()) {
                GridParser.DetectedObject target = targets.get(k);
                state.set(index++, 0, 0, 1.0);
                state.set(index++, 0, 0, (target.gridX + target.relativeX) / NeuralNetwork.GRID_SIZE);
                state.set(index++, 0, 0, (target.gridY + target.relativeY) / NeuralNetwork.GRID_SIZE);
                state.set(index++, 0, 0, target.classId / 2.0);
            } else {
                for (int j = 0; j < 4; j++) {
                    state.set(index++, 0, 0, 0.0);
                }
            }
        }

        state.set(index++, 0, 0, clamp(robot.intakeFill, 0.0, 1.0));
        state.set(index++, 0, 0, clamp(robot.timeRemainingSeconds / MAX_TIME_SECONDS, 0.0, 1.0));
        state.set(index++, 0, 0, robot.allianceBlue ? 1.0 : 0.0);
        return state;
    }

    /**
     * Up to MAX_TARGETS detections, most confident first (so slot 1 is the same "best target"
     * the single-target version used). Class 2 is excluded, as before.
     */
    public static List<GridParser.DetectedObject> getTopTargets(List<GridParser.DetectedObject> detections) {
        List<GridParser.DetectedObject> eligible = new ArrayList<>();
        if (detections != null) {
            for (GridParser.DetectedObject obj : detections) {
                if (obj.classId != 2) {
                    eligible.add(obj);
                }
            }
        }
        eligible.sort((a, b) -> Double.compare(b.confidence, a.confidence));
        return eligible.size() > MAX_TARGETS ? new ArrayList<>(eligible.subList(0, MAX_TARGETS)) : eligible;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
