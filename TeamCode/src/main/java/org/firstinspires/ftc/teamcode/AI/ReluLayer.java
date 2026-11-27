package org.firstinspires.ftc.teamcode.AI;
public class ReluLayer {
    private Tensor lastInput;
    public ReluLayer() {
    }
    public Tensor forward(Tensor input) {
        int height = input.getHeight();
        int width = input.getWidth();
        int channels = input.getChannels();
        this.lastInput = input;
        Tensor output = new Tensor(height, width, channels);
        for (int c = 0; c < channels; c++) {
            for (int h = 0; h < height; h++) {
                for (int w = 0; w < width; w++) {
                    double value = input.get(h, w, c);
                    output.set(h, w, c, Math.max(0.0, value));
                }
            }
        }
        return output;
    }
    public Tensor backward(Tensor dOutput) {
        Tensor dInput = new Tensor(lastInput.getHeight(), lastInput.getWidth(), lastInput.getChannels());
        for (int c = 0; c < lastInput.getChannels(); c++) {
            for (int h = 0; h < lastInput.getHeight(); h++) {
                for (int w = 0; w < lastInput.getWidth(); w++) {
                    if (lastInput.get(h, w, c) > 0) {
                        dInput.set(h, w, c, dOutput.get(h, w, c));
                    } else {
                        dInput.set(h, w, c, 0.0);
                    }
                }
            }
        }
        return dInput;
    }
}