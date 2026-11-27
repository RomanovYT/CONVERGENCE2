package org.firstinspires.ftc.teamcode.AI;
import java.util.Random;
public class Tensor {
    private final int height;
    private final int width;
    private final int channels;
    private final double[] data;
    public Tensor(int height, int width, int channels) {
        this.height = height;
        this.width = width;
        this.channels = channels;
        int totalSize = height * width * channels;
        this.data = new double[totalSize];
    }
    public Tensor(int height, int width) {
        this(height, width, 1);
    }
    private int getFlatIndex(int h, int w, int c) {
        if (h < 0 || h >= this.height || w < 0 || w >= this.width || c < 0 || c >= this.channels) {
            throw new IndexOutOfBoundsException("Tensor index (" + h + ", " + w + ", " + c + ") is out of bounds!");
        }
        int flatIndex = (h * this.width * this.channels) +(w * this.channels) + c;
        return flatIndex;
    }
    public void set(int h, int w, int c, double value) {
        int index = getFlatIndex(h, w, c);
        this.data[index] = value;
    }
    public double get(int h, int w, int c) {
        int index = getFlatIndex(h, w, c);
        return this.data[index];
    }
    public Tensor scale(double factor) {
        Tensor result = new Tensor(this.height, this.width, this.channels);
        for (int i = 0; i < this.data.length; i++) {
            result.data[i] = this.data[i] * factor;
        }
        return result;
    }
    public Tensor multiply(Tensor other) {
        if (this.width != other.height) {
            throw new IllegalArgumentException(
                    "Incompatible dimensions: this width (" + this.width + ") must match other height (" + other.height + ")."
            );
        }
        if (this.channels != other.channels) {
            throw new IllegalArgumentException("Channel counts must match.");
        }
        Tensor result = new Tensor(this.height, other.width, this.channels);
        for (int c = 0; c < this.channels; c++) {
            for (int i = 0; i < this.height; i++) {
                for (int j = 0; j < other.width; j++) {
                    double sum = 0.0;
                    for (int k = 0; k < this.width; k++) {
                        sum += this.get (i, k, c) * other.get(k, j, c);
                    }
                    result.set(i, j, c, sum);
                }
            }
        }
        return result;
    }
    public Tensor add(Tensor other) {
        if (this.height != other.height || this.width != other.width || this.channels != other.channels) {
            throw new IllegalArgumentException("Dimensions must match perfectly for addition.");
        }
        Tensor result = new Tensor(this.height, this.width, this.channels);
        for (int i = 0; i < this.data.length; i++) {
            result.data[i] = this.data[i] + other.data[i];
        }
        return result;
    }
    public Tensor transpose() {
        Tensor result = new Tensor(this.width, this.height, this.channels);
        for (int c = 0; c < this.channels; c++) {
            for (int h = 0; h < this.height; h++) {
                for (int w = 0; w < this.width; w++) {
                    double value = this.get(h, w, c);
                    result.set(w, h, c, value);
                }
            }
        }
        return result;
    }
    public static Tensor randomHe(int height, int width, int channels, int fanIn) {
        Tensor result = new Tensor(height, width, channels);
        Random random = new Random();
        double stddev = Math.sqrt(2.0 / fanIn);
        for (int i = 0; i < result.data.length; i++) {
            result.data[i] = random.nextGaussian() * stddev;}
        return result;
    }
    public int getHeight() { return height; }
    public int getWidth() { return width; }
    public int getChannels() { return channels; }
}