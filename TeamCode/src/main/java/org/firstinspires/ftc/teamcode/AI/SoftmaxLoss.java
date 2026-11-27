package org.firstinspires.ftc.teamcode.AI;
public class SoftmaxLoss {
    public Tensor softmax(Tensor input) {
        int nodes = input.getHeight();
        Tensor probabilities = new Tensor(nodes, 1, 1);
        double maxVal = -Double.MAX_VALUE;
        for (int i = 0; i < nodes; i++) {
            double val = input.get (i, 0, 0);
            if (val > maxVal) {
                maxVal = val;
            }
        }
        double sum = 0.0;
        for (int i = 0; i < nodes; i++) {
            double expVal = Math.exp(input.get(i, 0, 0) - maxVal);
            probabilities.set(i, 0, 0, expVal);
            sum += expVal;
        }
        for (int i = 0; i < nodes; i++) {
            double prob = probabilities.get(i, 0, 0) / sum;
            probabilities.set(i, 0, 0, prob);
        }
        return probabilities;
    }
    public double crossEntropy(Tensor probabilities, int correctClassIndex) {
        if (probabilities == null || correctClassIndex < 0 || correctClassIndex >= probabilities.getHeight()) {
            return 0.0;
        }
        double predictedProb = probabilities.get(correctClassIndex, 0, 0);
        double epsilon = 1e-15;
        return -Math.log(predictedProb + epsilon);
    }
    public Tensor getGradient(Tensor probabilities, int correctClassIndex) {
        if (probabilities == null) {
            return null;
        }
        int nodes = probabilities.getHeight();
        Tensor gradient = new Tensor(nodes, 1, 1);
        for (int i = 0; i < nodes; i++) {
            double p = probabilities.get(i, 0, 0);
            if (i == correctClassIndex) {
                gradient.set(i, 0, 0, p - 1.0);
            } else {
                gradient.set(i, 0, 0, p - 0.0);
            }
        }
        return gradient;
    }
}