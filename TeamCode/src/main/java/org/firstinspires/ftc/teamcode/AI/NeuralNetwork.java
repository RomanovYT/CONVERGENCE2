package org.firstinspires.ftc.teamcode.AI;
public class NeuralNetwork {
    private final ConvLayer conv;
    private final ReluLayer relu;
    private final PoolLayer pool;
    private final DenseLayer dense;
    public static final int GRID_SIZE = 7;
    public static final int VALUES_PER_CELL = 6;
    public static final int TOTAL_OUTPUTS = GRID_SIZE * GRID_SIZE * VALUES_PER_CELL;
    public NeuralNetwork() {
        this.conv = new ConvLayer(3, 8, 3);
        this.relu = new ReluLayer();
        this.pool = new PoolLayer(2, 2);
        this.dense = new DenseLayer(1352, TOTAL_OUTPUTS);
    }
    public Tensor forward(Tensor input) {
        if (input == null) {
            return null;
        }
        Tensor step1 = this.conv.forward(input);
        Tensor step2 = this.relu.forward(step1);
        Tensor step3 = this.pool.forward(step2);
        Tensor rawFinalOutput = this.dense.forward(step3);
        return GridActivation.activate(rawFinalOutput);
    }
    public double train(Tensor input, int correctClassIndex, double learningRate) {
        if (input == null) {
            return 0.0;
        }
        Tensor step1 = this.conv.forward(input);
        Tensor step2 = this.relu.forward(step1);
        Tensor step3 = this.pool.forward(step2);
        Tensor finalOutput = this.dense.forward(step3);
        SoftmaxLoss sm = new SoftmaxLoss();
        Tensor probabilities = sm.softmax(finalOutput);
        double loss = sm.crossEntropy(probabilities, correctClassIndex);
        Tensor initialGradient = sm.getGradient(probabilities, correctClassIndex);
        Tensor dDense = this.dense.backward(initialGradient, learningRate);
        Tensor dPoolOutput = new Tensor(13, 13, 8);
        int index = 0;
        for (int c = 0; c < 8; c++) {
            for (int h = 0; h < 13; h++) {
                for (int w = 0; w < 13; w++) {
                    dPoolOutput.set(h, w, c, dDense.get(index, 0, 0));
                    index++;
                }
            }
        }
        Tensor dReluOutput = this.pool.backward(dPoolOutput);
        Tensor dConvOutput = this.relu.backward(dReluOutput);
        Tensor dFinal = this.conv.backward(dConvOutput, learningRate);
        return loss;
    }
}