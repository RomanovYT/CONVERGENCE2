package org.firstinspires.ftc.teamcode.AI;
public class GridActivation {
    private static double sigmoid(double x) {
        return 1.0 / (1.0 + Math.exp(-x));
    }
    public static Tensor activate(Tensor rawDenseOutput) {
        if (rawDenseOutput == null) {
            return new Tensor(294, 1, 1);
        }
        int totalCells = 49;
        Tensor activated = new Tensor(rawDenseOutput.getHeight(), 1, 1);
        int index = 0;
        for (int i = 0; i < totalCells; i++) {
            activated.set(index, 0, 0, sigmoid(rawDenseOutput.get(index, 0, 0)));
            index++;
            activated.set(index, 0, 0, sigmoid(rawDenseOutput.get(index, 0, 0)));
            index++;
            activated.set(index, 0, 0, sigmoid(rawDenseOutput.get(index, 0, 0)));
            index++;
            double rawClass0 = rawDenseOutput.get(index, 0, 0);
            double rawClass1 = rawDenseOutput.get(index + 1, 0, 0);
            double rawClass2 = rawDenseOutput.get(index + 2, 0, 0);
            double max = Math.max(rawClass0, Math.max(rawClass1, rawClass2));
            double exp0 = Math.exp(rawClass0 - max);
            double exp1 = Math.exp(rawClass1 - max);
            double exp2 = Math.exp(rawClass2 - max);
            double sumExp = exp0 + exp1 + exp2;
            activated.set(index, 0, 0, exp0 / sumExp);
            activated.set(index + 1, 0, 0, exp1 / sumExp);
            activated.set(index + 2, 0, 0, exp2 / sumExp);
            index += 3;
        }
        return activated;
    }
}