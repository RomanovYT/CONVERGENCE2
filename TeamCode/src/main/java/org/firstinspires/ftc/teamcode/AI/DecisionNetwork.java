package org.firstinspires.ftc.teamcode.AI;
public class DecisionNetwork {
    private final DenseLayer hiddenLayer;
    private final ReluLayer relu;
    private final DenseLayer outputLayer;
    public DecisionNetwork() {
        this.hiddenLayer = new DenseLayer(StateVectorizer.VECTOR_SIZE, 32);
        this.relu = new ReluLayer();
        this.outputLayer = new DenseLayer(32, 4);
    }
    public Tensor forward(Tensor stateVector) {
        if (stateVector == null) {
            return new Tensor(4, 1, 1);
        }
        Tensor step1 = this.hiddenLayer.forward(stateVector);
        Tensor step2 = this.relu.forward(step1);
        Tensor rawOutputs = this.outputLayer.forward(step2);
        return applyTanh(rawOutputs);
    }
    public Tensor backward(Tensor gradients, double learningRate) {
        Tensor dHidden2 = this.outputLayer.backward(gradients, learningRate);
        Tensor dHidden1 = this.relu.backward(dHidden2);
        return this.hiddenLayer.backward(dHidden1, learningRate);
    }
    private Tensor applyTanh(Tensor input) {
        Tensor activated = new Tensor(input.getHeight(), 1, 1);
        for (int i = 0; i < input.getHeight(); i++) {
            double rawVal = input.get(i, 0, 0);
            activated.set(i, 0, 0, Math.tanh(rawVal));
        }
        return activated;
    }
}