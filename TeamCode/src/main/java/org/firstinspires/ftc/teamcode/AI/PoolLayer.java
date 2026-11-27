package org.firstinspires.ftc.teamcode.AI;
public class PoolLayer {
    private final int poolSize;
    private final int stride;
    private Tensor lastInput;
    public PoolLayer(int poolSize, int stride) {
        this.poolSize = poolSize;
        this.stride = stride;
    }
    public Tensor forward(Tensor input) {
        int inHeight = input.getHeight();
        int inWidth = input.getWidth();
        int channels = input.getChannels();
        int outHeight = (inHeight - poolSize) / stride + 1;
        int outWidth = (inWidth - poolSize) / stride + 1;
        this.lastInput = input;
        Tensor output = new Tensor(outHeight, outWidth, channels);
        for (int c = 0; c < channels; c++) {
            for (int y = 0; y < outHeight; y++) {
                for (int x = 0; x < outWidth; x++) {
                    double maxVal = -Double.MAX_VALUE;
                    for (int py = 0; py < poolSize; py++) {
                        for (int px = 0; px < poolSize; px++) {
                            int inY = (y *stride) + py;
                            int inX = (x * stride) + px;
                            double val = input.get(inY, inX, c);
                            if (val > maxVal) {
                                maxVal = val;
                            }
                        }
                    }
                    output.set(y, x, c, maxVal);
                }
            }
        }
        return output;
    }
    public Tensor backward(Tensor dOutput) {
        Tensor dInput = new Tensor(lastInput.getHeight(), lastInput.getWidth(), lastInput.getChannels());
        int outHeight = dOutput.getHeight();
        int outWidth = dOutput.getWidth();
        int channels = dOutput.getChannels();
        for (int c = 0; c < channels; c++) {
            for (int y = 0; y < outHeight; y++) {
                for (int x = 0; x < outWidth; x++) {
                    double maxVal = -Double.MAX_VALUE;
                    int maxInY = -1;
                    int maxInX = -1;
                    for (int py = 0; py < poolSize; py++) {
                        for (int px = 0; px < poolSize; px++) {
                            int inY = (y * stride) + py;
                            int inX = (x * stride) + px;
                            double val = lastInput.get(inY, inX, c);
                            if (val > maxVal) {
                                maxVal = val;
                                maxInY = inY;
                                maxInX = inX;
                            }
                        }
                    }
                    if (maxInY != -1 && maxInX != -1) {
                        double currentGrad = dInput.get(maxInY, maxInX, c);
                        dInput.set(maxInY, maxInX, c, currentGrad + dOutput.get(y, x, c));
                    }
                }
            }
        }
        return dInput;
    }
}