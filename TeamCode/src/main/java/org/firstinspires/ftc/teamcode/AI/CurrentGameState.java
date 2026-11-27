package org.firstinspires.ftc.teamcode.AI;
import java.util.ArrayList;
import java.util.List;
public class CurrentGameState {
    public final List<GridParser.DetectedObject> visionDetections;
    public final double drivePower;
    public final double strafePower;
    public final double turnPower;
    public final double intakePower;
    public final boolean hasValidTarget;
    public CurrentGameState(
            List<GridParser.DetectedObject> visionDetections,
            double drivePower, double strafePower, double turnPower, double intakePower) {
        this.visionDetections = (visionDetections != null) ? visionDetections : new ArrayList<>();
        this.drivePower = drivePower;
        this.strafePower = strafePower;
        this.turnPower = turnPower;
        this.intakePower = intakePower;
        this.hasValidTarget = !this.visionDetections.isEmpty();
    }
    public static CurrentGameState empty() {
        return new CurrentGameState(new ArrayList<>(), 0.0, 0.0, 0.0, 0.0);
    }
}