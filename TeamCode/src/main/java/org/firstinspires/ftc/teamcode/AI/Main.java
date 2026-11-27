package org.firstinspires.ftc.teamcode.AI;
import java.io.IOException;
public class Main {
    public static void main(String[] args) {
        System.out.println("Initializing Neural Network...");
        NeuralNetwork network = new NeuralNetwork();
        int epochs = 10;
        double learningRate = 0.01;
        // Mock Dataset
        String [] imagePaths = {
                "path/to/image1.jpg",
                "path/to/image2.jpg",
                "path/to/image3.jpg",
        };
        // Correct Answers (i.e. 0=Cat, 1=Dog, 2=Brd...)
        int[] labels = { 0, 1, 2};
        System.out.println("Starting Training");
        for (int epoch = 1; epoch <= epochs; epoch++) {
            double totalLoss = 0.0;
            int correctPredictions = 0;
            for (int i = 0; i < imagePaths.length; i++) {
                try {
                    Tensor inputImage = ImageLoader.loadImage(imagePaths[i]);
                    int correctLabel = labels[i];
                    double loss = network.train(inputImage, correctLabel, learningRate);
                    totalLoss += loss;
                    Tensor probabilities = network.forward(inputImage);
                    int predictedLabel = getHighestProbabilityIndex(probabilities);
                    if (predictedLabel == correctLabel) {
                        correctPredictions++;
                    }
                } catch (IOException e) {
                    System.out.println("Error loading image: " + imagePaths[i]);
                }
            }
            double averageLoss = totalLoss / imagePaths.length;
            double accuracy = ((double) correctPredictions / imagePaths.length) * 100;
            System.out.printf("Epoch %d/%d | Loss: %.4f | Accuracy %.2f%%\n",
                    epoch, epochs, averageLoss, accuracy);
        }
        System.out.println("Training Complete");
    }
    private static int getHighestProbabilityIndex(Tensor probabilities) {
        if (probabilities == null) {
            return -1;
        }
        int maxIndex = 0;
        double maxProb = -1.0;
        for (int i = 0; i < probabilities.getHeight(); i++) {
            double prob = probabilities.get(i, 0, 0);
            if (prob > maxProb) {
                maxProb = prob;
                maxIndex = i;
            }
        }
        return maxIndex;
    }
}