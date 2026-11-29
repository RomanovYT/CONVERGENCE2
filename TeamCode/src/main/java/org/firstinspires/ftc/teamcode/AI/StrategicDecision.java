package org.firstinspires.ftc.teamcode.AI;

public final class StrategicDecision {
    public final StrategyAction action;
    public final double[] actionProbabilities;
    public final double fireProbability;

    public StrategicDecision(StrategyAction action, double[] actionProbabilities, double fireProbability) {
        this.action = action;
        this.actionProbabilities = actionProbabilities;
        this.fireProbability = fireProbability;
    }

    public double confidence() {
        if (actionProbabilities == null || action.ordinal() >= actionProbabilities.length) {
            return 0.0;
        }
        return actionProbabilities[action.ordinal()];
    }

    public static StrategicDecision empty() {
        int n = StrategyAction.COUNT;
        double[] probs = new double[n];
        for (int i = 0; i < n; i++) {
            probs[i] = 1.0 / n;
        }
        return new StrategicDecision(StrategyAction.STAY, probs, 0.0);
    }
}
