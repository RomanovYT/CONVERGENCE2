package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;


public class IncrementServo {
    private final Servo servo;
    private double position;
    private final double maxPos;
    private final double minPos;
    private final double stepSize;

    private boolean lastIncreaseState;
    private boolean lastDecreaseState;

    public IncrementServo(Servo servo, double startPos, double maxPos, double minPos, double stepSize) {
        this.servo = servo;
        this.position = startPos;
        this.maxPos = maxPos;
        this.minPos = minPos;
        this.stepSize = stepSize;

        servo.setPosition(startPos);
    }
    // detects single presses of the buttons
    public void update(boolean increaseButton, boolean decreaseButton) {
        if (increaseButton && !lastIncreaseState) {
            position = Math.min(position + stepSize, maxPos);
            servo.setPosition(position);
        }
        if (decreaseButton && !lastDecreaseState) {
            position = Math.max(position - stepSize, minPos);
            servo.setPosition(position);
        }

        lastIncreaseState = increaseButton;
        lastDecreaseState = decreaseButton;
    }
    public void setPosition(double targetPos) {
        position = Math.max(minPos, Math.min(targetPos, maxPos));
        servo.setPosition(position);
    }
    // use get position for telemetry
    public double getPosition() {
        return position;
    }
}
