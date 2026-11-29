package org.firstinspires.ftc.teamcode.AI;
public class NeuralNetwork {
    // Single source of truth for the input frame size. FrameGrabberProcessor resizes frames
    // to this, and every layer size below is derived from it, so changing it (e.g. to 28)
    // keeps the layers consistent automatically.
    public static final int INPUT_SIZE = 64;
    public static final int INPUT_CHANNELS = 3;

    private static final int CONV_FILTERS = 8;
    private static final int CONV_KERNEL = 3;
    private static final int POOL_SIZE = 2;
    private static final int POOL_STRIDE = 2;

    // 64 -> conv 62 -> pool 31 -> 31 * 31 * 8 = 7688 values into the dense layer
    // (28 -> conv 26 -> pool 13 -> 1352)
    public static final int CONV_OUT_SIZE = INPUT_SIZE - CONV_KERNEL + 1;
    public static final int POOL_OUT_SIZE = (CONV_OUT_SIZE - POOL_SIZE) / POOL_STRIDE + 1;
    public static final int FLATTENED_SIZE = POOL_OUT_SIZE * POOL_OUT_SIZE * CONV_FILTERS;

    private final ConvLayer conv;
    private final ReluLayer relu;
    private final PoolLayer pool;
    private final DenseLayer dense;
    public static final int GRID_SIZE = 7;
    public static final int VALUES_PER_CELL = 6;
    public static final int TOTAL_OUTPUTS = GRID_SIZE * GRID_SIZE * VALUES_PER_CELL;
    public static final String CONV_WEIGHT = "vision.conv.weight";
    public static final String CONV_BIAS = "vision.conv.bias";
    public static final String DENSE_WEIGHT = "vision.dense.weight";
    public static final String DENSE_BIAS = "vision.dense.bias";

    public NeuralNetwork() {
        this.conv = new ConvLayer(INPUT_CHANNELS, CONV_FILTERS, CONV_KERNEL);
        this.relu = new ReluLayer();
        this.pool = new PoolLayer(POOL_SIZE, POOL_STRIDE);
        this.dense = new DenseLayer(FLATTENED_SIZE, TOTAL_OUTPUTS);
    }
    /** Copies this network's weights into a WeightFile (shapes: conv [filters, in, k, k], dense [out, in]). */
    public void exportTo(WeightFile file) {
        file.putMeta("vision_input_size", String.valueOf(INPUT_SIZE));
        file.putTensor(CONV_WEIGHT, new int[]{CONV_FILTERS, INPUT_CHANNELS, CONV_KERNEL, CONV_KERNEL}, conv.getWeights());
        file.putTensor(CONV_BIAS, new int[]{CONV_FILTERS}, conv.getBiases());
        file.putTensor(DENSE_WEIGHT, new int[]{TOTAL_OUTPUTS, FLATTENED_SIZE}, dense.getWeights());
        file.putTensor(DENSE_BIAS, new int[]{TOTAL_OUTPUTS}, dense.getBiases());
    }

    /**
     * Loads weights from a file. Everything is checked first; if anything is wrong this throws
     * and the network is left exactly as it was.
     */
    public void importFrom(WeightFile file) throws WeightFile.FormatException {
        String size = file.getMeta("vision_input_size");
        if (size != null && !size.equals(String.valueOf(INPUT_SIZE))) {
            throw new WeightFile.FormatException("weights were trained for " + size + "x" + size
                    + " images but this build uses NeuralNetwork.INPUT_SIZE = " + INPUT_SIZE);
        }
        WeightFile.Entry convW = file.requireTensor(CONV_WEIGHT, CONV_FILTERS, INPUT_CHANNELS, CONV_KERNEL, CONV_KERNEL);
        WeightFile.Entry convB = file.requireTensor(CONV_BIAS, CONV_FILTERS);
        WeightFile.Entry denseW = file.requireTensor(DENSE_WEIGHT, TOTAL_OUTPUTS, FLATTENED_SIZE);
        WeightFile.Entry denseB = file.requireTensor(DENSE_BIAS, TOTAL_OUTPUTS);
        conv.setParameters(toDouble(convW.data), toDouble(convB.data));
        dense.setParameters(toDouble(denseW.data), toDouble(denseB.data));
    }

    public void saveWeights(java.io.File file) throws java.io.IOException {
        WeightFile weightFile = new WeightFile();
        exportTo(weightFile);
        weightFile.write(file);
    }

    public void loadWeights(java.io.File file) throws java.io.IOException {
        importFrom(WeightFile.read(file));
    }

    static double[] toDouble(float[] values) {
        double[] out = new double[values.length];
        for (int i = 0; i < out.length; i++) {
            out[i] = values[i];
        }
        return out;
    }

    private static void checkInputSize(Tensor input) {
        if (input.getHeight() != INPUT_SIZE
                || input.getWidth() != INPUT_SIZE
                || input.getChannels() != INPUT_CHANNELS) {
            throw new IllegalArgumentException(
                    "NeuralNetwork expects " + INPUT_SIZE + "x" + INPUT_SIZE + "x" + INPUT_CHANNELS
                            + " input but got " + input.getHeight() + "x" + input.getWidth()
                            + "x" + input.getChannels()
                            + ". Resize the image to NeuralNetwork.INPUT_SIZE first.");
        }
    }
    public Tensor forward(Tensor input) {
        if (input == null) {
            return null;
        }
        checkInputSize(input);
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
        checkInputSize(input);
        Tensor step1 = this.conv.forward(input);
        Tensor step2 = this.relu.forward(step1);
        Tensor step3 = this.pool.forward(step2);
        Tensor finalOutput = this.dense.forward(step3);
        SoftmaxLoss sm = new SoftmaxLoss();
        Tensor probabilities = sm.softmax(finalOutput);
        double loss = sm.crossEntropy(probabilities, correctClassIndex);
        Tensor initialGradient = sm.getGradient(probabilities, correctClassIndex);
        Tensor dDense = this.dense.backward(initialGradient, learningRate);
        Tensor dPoolOutput = new Tensor(POOL_OUT_SIZE, POOL_OUT_SIZE, CONV_FILTERS);
        int index = 0;
        for (int c = 0; c < CONV_FILTERS; c++) {
            for (int h = 0; h < POOL_OUT_SIZE; h++) {
                for (int w = 0; w < POOL_OUT_SIZE; w++) {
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
