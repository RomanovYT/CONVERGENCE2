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
    public final StrategicDecision decision;

    public CurrentGameState(
            List<GridParser.DetectedObject> visionDetections,
            double drivePower, double strafePower, double turnPower, double intakePower,
            StrategicDecision decision) {
        this.visionDetections = (visionDetections != null) ? visionDetections : new ArrayList<>();
        this.drivePower = drivePower;
        this.strafePower = strafePower;
        this.turnPower = turnPower;
        this.intakePower = intakePower;
        this.hasValidTarget = !this.visionDetections.isEmpty();
        this.decision = decision != null ? decision : StrategicDecision.empty();
    }
    public static CurrentGameState empty() {
        return new CurrentGameState(new ArrayList<>(), 0.0, 0.0, 0.0, 0.0, StrategicDecision.empty());
    }
}
