package org.firstinspires.ftc.teamcode.AI;
public class DecisionNetwork {
    private final DenseLayer hiddenLayer;
    private final ReluLayer relu;
    private final DenseLayer outputLayer;
    public static final int HIDDEN_SIZE = 32;
    /** One logit per StrategyAction, then one logit for "fire". */
    public static final int OUTPUT_SIZE = StrategyAction.COUNT + 1;
    public static final String HIDDEN_WEIGHT = "decision.hidden.weight";
    public static final String HIDDEN_BIAS = "decision.hidden.bias";
    public static final String OUTPUT_WEIGHT = "decision.output.weight";
    public static final String OUTPUT_BIAS = "decision.output.bias";
    public static final String FEATURES_META = "state_features";
    public static final String ACTIONS_META = "decision_actions";

    public DecisionNetwork() {
        this.hiddenLayer = new DenseLayer(StateVectorizer.VECTOR_SIZE, HIDDEN_SIZE);
        this.relu = new ReluLayer();
        this.outputLayer = new DenseLayer(HIDDEN_SIZE, OUTPUT_SIZE);
    }

    private static String currentFeatureList() {
        return String.join(",", StateVectorizer.FEATURE_NAMES);
    }

    /** Copies this network's weights (and the feature order they expect) into a WeightFile. */
    public void exportTo(WeightFile file) {
        file.putMeta(FEATURES_META, currentFeatureList());
        file.putMeta(ACTIONS_META, StrategyAction.namesJoined());
        file.putTensor(HIDDEN_WEIGHT, new int[]{HIDDEN_SIZE, StateVectorizer.VECTOR_SIZE}, hiddenLayer.getWeights());
        file.putTensor(HIDDEN_BIAS, new int[]{HIDDEN_SIZE}, hiddenLayer.getBiases());
        file.putTensor(OUTPUT_WEIGHT, new int[]{OUTPUT_SIZE, HIDDEN_SIZE}, outputLayer.getWeights());
        file.putTensor(OUTPUT_BIAS, new int[]{OUTPUT_SIZE}, outputLayer.getBiases());
    }

    /**
     * Loads weights from a file. The file must say which state features (and in what order) it was
     * trained on, and that must match this build exactly. Everything is checked before anything is
     * changed, so a bad file leaves the network untouched.
     */
    public void importFrom(WeightFile file) throws WeightFile.FormatException {
        String features = file.getMeta(FEATURES_META);
        if (features == null) {
            throw new WeightFile.FormatException("file does not record its '" + FEATURES_META
                    + "' (the input feature order), so it can't be checked against this build");
        }
        if (!features.equals(currentFeatureList())) {
            String[] theirs = features.split(",", -1);
            String[] ours = StateVectorizer.FEATURE_NAMES;
            int i = 0;
            while (i < theirs.length && i < ours.length && theirs[i].equals(ours[i])) {
                i++;
            }
            throw new WeightFile.FormatException("state features differ: file has " + theirs.length
                    + ", this build has " + ours.length + "; first difference at position " + i
                    + " (file: " + (i < theirs.length ? theirs[i] : "<end>")
                    + ", build: " + (i < ours.length ? ours[i] : "<end>") + ")");
        }
        String actions = file.getMeta(ACTIONS_META);
        if (actions == null) {
            throw new WeightFile.FormatException("file does not record its '" + ACTIONS_META
                    + "' - it looks like weights from the old stick-output network, which this build can't use");
        }
        if (!actions.equals(StrategyAction.namesJoined())) {
            throw new WeightFile.FormatException("file was trained for the actions [" + actions
                    + "] but this build's actions are [" + StrategyAction.namesJoined() + "] (same names, same order required)");
        }
        WeightFile.Entry hiddenW = file.requireTensor(HIDDEN_WEIGHT, HIDDEN_SIZE, StateVectorizer.VECTOR_SIZE);
        WeightFile.Entry hiddenB = file.requireTensor(HIDDEN_BIAS, HIDDEN_SIZE);
        WeightFile.Entry outW = file.requireTensor(OUTPUT_WEIGHT, OUTPUT_SIZE, HIDDEN_SIZE);
        WeightFile.Entry outB = file.requireTensor(OUTPUT_BIAS, OUTPUT_SIZE);
        hiddenLayer.setParameters(NeuralNetwork.toDouble(hiddenW.data), NeuralNetwork.toDouble(hiddenB.data));
        outputLayer.setParameters(NeuralNetwork.toDouble(outW.data), NeuralNetwork.toDouble(outB.data));
    }

    public void saveWeights(java.io.File file) throws java.io.IOException {
        WeightFile weightFile = new WeightFile();
        exportTo(weightFile);
        weightFile.write(file);
    }

    public void loadWeights(java.io.File file) throws java.io.IOException {
        importFrom(WeightFile.read(file));
    }
    /** Raw output logits: StrategyAction.COUNT action logits followed by one fire logit. */
    public Tensor forward(Tensor stateVector) {
        if (stateVector == null) {
            return new Tensor(OUTPUT_SIZE, 1, 1);
        }
        Tensor step1 = this.hiddenLayer.forward(stateVector);
        Tensor step2 = this.relu.forward(step1);
        return this.outputLayer.forward(step2);
    }

    /** Runs the network and turns the logits into a decision (softmax over actions, sigmoid for fire). */
    public StrategicDecision decide(Tensor stateVector) {
        return toDecision(forward(stateVector));
    }

    public static StrategicDecision toDecision(Tensor logits) {
        int n = StrategyAction.COUNT;
        double max = -Double.MAX_VALUE;
        for (int i = 0; i < n; i++) {
            max = Math.max(max, logits.get(i, 0, 0));
        }
        double[] probabilities = new double[n];
        double sum = 0.0;
        for (int i = 0; i < n; i++) {
            probabilities[i] = Math.exp(logits.get(i, 0, 0) - max);
            sum += probabilities[i];
        }
        int best = 0;
        for (int i = 0; i < n; i++) {
            probabilities[i] /= sum;
            if (probabilities[i] > probabilities[best]) {
                best = i;
            }
        }
        double fire = 1.0 / (1.0 + Math.exp(-logits.get(n, 0, 0)));
        return new StrategicDecision(StrategyAction.values()[best], probabilities, fire);
    }

    /** Backpropagates a gradient with respect to the raw logits (see DecisionTrainingLoss). */
    public Tensor backward(Tensor gradients, double learningRate) {
        Tensor dHidden2 = this.outputLayer.backward(gradients, learningRate);
        Tensor dHidden1 = this.relu.backward(dHidden2);
        return this.hiddenLayer.backward(dHidden1, learningRate);
    }
}
