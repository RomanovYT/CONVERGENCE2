package org.firstinspires.ftc.teamcode.AI;
public class DenseLayer {
    private final int inNodes;
    private final int outNodes;
    private final Tensor weights;
    private final Tensor biases;
    private Tensor lastInput;
    public DenseLayer(int inNodes, int outNodes) {
        this.inNodes = inNodes;
        this.outNodes = outNodes;
        this.weights = Tensor.randomHe(outNodes, inNodes, 1, inNodes);
        this.biases = new Tensor(outNodes, 1, 1);
    }
    public int getInNodes() {
        return inNodes;
    }

    public int getOutNodes() {
        return outNodes;
    }

    /** Weights as [out][in], row-major (same as a PyTorch Linear.weight). */
    public double[] getWeights() {
        double[] out = new double[outNodes * inNodes];
        for (int o = 0; o < outNodes; o++) {
            for (int i = 0; i < inNodes; i++) {
                out[o * inNodes + i] = weights.get(o, i, 0);
            }
        }
        return out;
    }

    public double[] getBiases() {
        double[] out = new double[outNodes];
        for (int o = 0; o < outNodes; o++) {
            out[o] = biases.get(o, 0, 0);
        }
        return out;
    }

    /** Replaces all parameters. weights is [out][in] row-major. */
    public void setParameters(double[] newWeights, double[] newBiases) {
        if (newWeights.length != outNodes * inNodes || newBiases.length != outNodes) {
            throw new IllegalArgumentException("parameter sizes do not match this layer (" + outNodes + "x" + inNodes + ")");
        }
        for (int o = 0; o < outNodes; o++) {
            for (int i = 0; i < inNodes; i++) {
                weights.set(o, i, 0, newWeights[o * inNodes + i]);
            }
            biases.set(o, 0, 0, newBiases[o]);
        }
    }

    public Tensor forward(Tensor input) {
        int totalInputs = input.getHeight() * input.getWidth() * input.getChannels();
        if (totalInputs != this.inNodes) {
            throw new IllegalArgumentException(
                    "Input size mismatch. Expected " + inNodes + " but got " + totalInputs
            );
        }
        Tensor flattenedInput = new Tensor(inNodes, 1, 1);
        int index = 0;
        for (int c = 0; c < input.getChannels(); c++) {
            for (int h = 0; h < input.getHeight(); h++) {
                for (int w = 0; w < input.getWidth(); w++) {
                    flattenedInput.set(index, 0, 0, input.get(h, w, c));
                    index++;
                }
            }
        }
        this.lastInput = flattenedInput;
        Tensor output = this.weights.multiply(flattenedInput);
        output = output.add(this.biases);
        return output;
    }
    public Tensor backward(Tensor dOutput, double learningRate) {
        Tensor inputTransposed = this.lastInput.transpose();
        Tensor dWeights = dOutput.multiply(inputTransposed);
        Tensor weightsTransposed = this.weights.transpose();
        Tensor dInput = weightsTransposed.multiply(dOutput);
        for (int i = 0; i < this.weights.getHeight(); i++) {
            for (int j = 0; j < this.weights.getWidth(); j++) {
                double currentWeight = this.weights.get(i, j, 0);
                double gradient = dWeights.get(i, j, 0);
                this.weights.set(i, j, 0, currentWeight - (learningRate * gradient));
            }
            double currentBias = this.biases.get(i, 0, 0);
            double biasGradient = dOutput.get(i, 0, 0);
            this.biases.set(i, 0, 0, currentBias - (learningRate * biasGradient));
        }
        return dInput;
    }
}