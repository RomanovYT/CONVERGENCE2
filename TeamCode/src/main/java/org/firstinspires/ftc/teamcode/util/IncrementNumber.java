package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IncrementNumber {
    private static final double MAX_VALUE = 1000;
    private static final double MIN_VALUE = 0.001;
    private boolean lastIncreaseState = false;
    private boolean lastDecreaseState = false;
    private boolean lastStepIncreaseState = false;
    private boolean lastStepDecreaseState = false;
    private double value;
    private double stepSize = 1;

    public IncrementNumber(double startValue) {
        value = startValue;
    }
    public IncrementNumber(double startValue, double maxStep, double minStep) {}

    public void update(boolean increaseState, boolean decreaseState, boolean stepIncreaseState, boolean stepDecreaseState, Telemetry telemetry) {
        if (increaseState && !lastIncreaseState) {
            value += stepSize;
        }
        if (decreaseState && !lastDecreaseState) {
            value -= stepSize;
        }
        if (stepIncreaseState && !lastStepIncreaseState) {
            stepSize = Math.min(stepSize * 10, MAX_VALUE);
        }
        if (stepDecreaseState && !lastStepDecreaseState) {
            stepSize = Math.max(stepSize / 10, MIN_VALUE);
        }
        lastIncreaseState = increaseState;
        lastDecreaseState = decreaseState;
        lastStepIncreaseState = stepIncreaseState;
        lastStepDecreaseState = stepDecreaseState;
        if (telemetry != null) {
            telemetry.addData("Current Value", value);
            telemetry.addData("Current Step Size", stepSize);
        }
    }
    public double getValue() {
        return value;
    }
    public double getStepSize() {
        return stepSize;
    }
    public void setValue(double newValue) {
        value = newValue;
    }
}
