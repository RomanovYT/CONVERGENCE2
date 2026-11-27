package org.firstinspires.ftc.teamcode.AI;
public class DetectionLoss {
    public double calculateMSE(Tensor predictions, Tensor targets) {
        double totalLoss = 0.0;
        int index = 0;
        for (int i = 0; i < 49; i++) {
            double predObj = predictions.get(index, 0, 0);
            double targetObj = targets.get(index, 0, 0);
            totalLoss += Math.pow(predObj - targetObj, 2);
            index++;
            if (targetObj == 1.0) {
                totalLoss += Math.pow(predictions.get(index, 0, 0) - targets.get(index, 0, 0), 2);
                index++;
                totalLoss += Math.pow(predictions.get(index, 0, 0) - targets.get(index, 0, 0), 2);
                index++;
                totalLoss += Math.pow(predictions.get(index, 0, 0) - targets.get(index, 0, 0), 2);
                index++;
                totalLoss += Math.pow(predictions.get(index, 0, 0) - targets.get(index, 0, 0), 2);
                index++;
                totalLoss += Math.pow(predictions.get(index, 0, 0) - targets.get(index, 0, 0), 2);
                index++;
            } else {
                index += 5;
            }
        }
        return totalLoss / 49.0;
    }
    public Tensor getGradient(Tensor predictions, Tensor targets) {
        if (predictions == null || targets == null) {
            return new Tensor(294, 1, 1);
        }
        Tensor gradient = new Tensor(predictions.getHeight(), 1, 1);
        int index = 0;
        for (int i = 0; i < 49; i++) {
            double predObj = predictions.get(index, 0, 0);
            double targetObj = targets.get(index, 0, 0);
            double objGrad = 2.0 * (predObj - targetObj) * (predObj * (1.0 - predObj));
            gradient.set(index, 0, 0, objGrad);
            index++;
            if (targetObj == 1.0) {
                for (int j = 0; j < 5; j++) {
                    double predVal = predictions.get(index, 0, 0);
                    double targetVal = targets.get(index, 0, 0);
                    double grad = 2.0 * (predVal - targetVal) * (predVal * (1.0 - predVal));
                    gradient.set(index, 0, 0, grad);
                    index++;
                }
            } else {
                index += 5;
            }
        }
        return gradient;
    }
}