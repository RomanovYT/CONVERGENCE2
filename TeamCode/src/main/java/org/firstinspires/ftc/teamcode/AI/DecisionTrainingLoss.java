package org.firstinspires.ftc.teamcode.AI;

public class DecisionTrainingLoss {
    public double trainStep(DecisionNetwork network, Tensor stateVector, Tensor humanTargets, double learningRate) {
        Tensor aiPredictions = network.forward(stateVector);
        double totalLoss = 0.0;
        Tensor gradients = new Tensor(4, 1, 1);
        for (int i = 0; i < 4; i++) {
            double pred = aiPredictions.get(i, 0, 0);
            double target = humanTargets.get(i, 0, 0);
            totalLoss += Math.pow(pred - target, 2);
            double derivativeTanh = 1.0 - (pred * pred);
            double grad = 2.0 * (pred - target) * derivativeTanh;
            gradients.set(i, 0, 0, grad);
        }
        network.backward(gradients, learningRate);
        return totalLoss / 4.0;
    }
}