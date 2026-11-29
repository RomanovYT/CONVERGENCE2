package org.firstinspires.ftc.teamcode.AI;
public class ConvLayer {
    private final int numFilters;
    private final int filterSize;
    private final Tensor[] filters;
    private final double[] biases;
    private Tensor lastInput;
    public ConvLayer(int inChannels, int numFilters, int filterSize) {
        this.numFilters = numFilters;
        this.filterSize = filterSize;
        this.filters = new Tensor[numFilters];
        this.biases = new double[numFilters];
        int fanIn = filterSize * filterSize * inChannels;
        for (int i = 0; i < numFilters; i++) {
            this.filters[i] = Tensor.randomHe(filterSize, filterSize, inChannels, fanIn);
            this.biases[i] = 0.0;
        }
    }
    public int getNumFilters() {
        return numFilters;
    }

    public int getFilterSize() {
        return filterSize;
    }

    public int getInChannels() {
        return filters[0].getChannels();
    }

    /** Weights as [filter][inChannel][row][col], row-major (same as a PyTorch Conv2d.weight). */
    public double[] getWeights() {
        int inChannels = getInChannels();
        double[] out = new double[numFilters * inChannels * filterSize * filterSize];
        int index = 0;
        for (int f = 0; f < numFilters; f++) {
            for (int c = 0; c < inChannels; c++) {
                for (int fy = 0; fy < filterSize; fy++) {
                    for (int fx = 0; fx < filterSize; fx++) {
                        out[index++] = filters[f].get(fy, fx, c);
                    }
                }
            }
        }
        return out;
    }

    public double[] getBiases() {
        return biases.clone();
    }

    /** Replaces all parameters. weights is [filter][inChannel][row][col] row-major. */
    public void setParameters(double[] newWeights, double[] newBiases) {
        int inChannels = getInChannels();
        if (newWeights.length != numFilters * inChannels * filterSize * filterSize || newBiases.length != numFilters) {
            throw new IllegalArgumentException("parameter sizes do not match this layer");
        }
        int index = 0;
        for (int f = 0; f < numFilters; f++) {
            for (int c = 0; c < inChannels; c++) {
                for (int fy = 0; fy < filterSize; fy++) {
                    for (int fx = 0; fx < filterSize; fx++) {
                        filters[f].set(fy, fx, c, newWeights[index++]);
                    }
                }
            }
            biases[f] = newBiases[f];
        }
    }

    public Tensor forward(Tensor input) {
        int inHeight = input.getHeight();
        int inWidth = input.getWidth();
        int inChannels = input.getChannels();
        int outHeight = inHeight - filterSize + 1;
        int outWidth = inWidth - filterSize + 1;
        Tensor output = new Tensor(outHeight, outWidth, numFilters);
        this.lastInput = input;
        for (int f = 0; f < numFilters; f++) {
            Tensor currentFilter = filters[f];
            double currentBias = biases[f];
            for (int y = 0; y < outHeight; y++) {
                for (int x = 0; x < outWidth; x++) {
                    double sum = currentBias;
                    for (int c = 0; c < inChannels; c++) {
                        for (int fy = 0; fy < filterSize; fy++) {
                            for (int fx = 0; fx < filterSize; fx++) {
                                double inValue = input.get(y + fy, x + fx, c);
                                double weight = currentFilter.get(fy, fx, c);
                                sum += inValue * weight;
                            }
                        }
                    }
                    output.set(y, x, f, sum);
                }
            }
        }
        return output;
    }
    public Tensor backward(Tensor dOutput, double learningRate) {
        int outHeight = dOutput.getHeight();
        int outWidth = dOutput.getWidth();
        int inChannels = lastInput.getChannels();
        Tensor dInput = new Tensor(lastInput.getHeight(), lastInput.getWidth(), inChannels);
        Tensor[] dFilters = new Tensor[numFilters];
        double[] dBiases = new double[numFilters];
        for (int i = 0; i < numFilters; i++) {
            dFilters[i] = new Tensor(filterSize, filterSize, inChannels);
        }
        for (int f = 0; f < numFilters; f++) {
            for (int y = 0; y < outHeight; y++) {
                for (int x = 0; x < outWidth; x++) {
                    double dOutVal = dOutput.get(y, x, f);
                    dBiases[f] += dOutVal;
                    for (int c = 0; c < inChannels; c++) {
                        for (int fy = 0; fy < filterSize; fy++) {
                            for (int fx = 0; fx < filterSize; fx++) {
                                double inVal = lastInput.get(y + fy, x + fx, c);
                                double currentFilterGrad = dFilters[f].get(fy, fx, c);
                                dFilters[f].set(fy, fx, c, currentFilterGrad + (inVal * dOutVal));
                                double filterWeight = filters[f].get(fy, fx, c);
                                double currentInputGrad = dInput.get(y + fy, x + fx, c);
                                dInput.set(y + fy, x + fx, c, currentInputGrad + (filterWeight * dOutVal));
                            }
                        }
                    }
                }
            }
        }
        for (int f = 0; f < numFilters; f++) {
            biases[f] -= learningRate * dBiases[f];
            for (int c = 0; c < inChannels; c++) {
                for (int fy = 0; fy < filterSize; fy++) {
                    for (int fx = 0; fx < filterSize; fx++) {
                        double currentWeight = filters[f].get(fy, fx, c);
                        double grad = dFilters[f].get(fy, fx, c);
                        filters[f].set(fy, fx, c, currentWeight - (learningRate * grad));
                    }
                }
            }
        }
        return dInput;
    }
}