package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;


public class IncrementServo {
    private final Servo servo;
    private double position;
    private final double maxPos;
    private final double minPos;
    private final double stepSize;

    private boolean lastIncreaseState;
    private boolean lastDecreaseState;
    private boolean increaseLastPressed;
    private double holdIntervalMs;
    private final ElapsedTime holdTimer = new ElapsedTime();

    public IncrementServo(Servo servo, double startPos, double maxPos, double minPos, double stepSize) {
        this.servo = servo;
        this.position = startPos;
        this.maxPos = maxPos;
        this.minPos = minPos;
        this.stepSize = stepSize;
        this.holdIntervalMs = 45;

        servo.setPosition(startPos);
    }

    public IncrementServo(Servo servo, double startPos, double maxPos, double minPos, double stepSize, double holdIntervalMs) {
        this.servo = servo;
        this.position = startPos;
        this.maxPos = maxPos;
        this.minPos = minPos;
        this.stepSize = stepSize;
        this.holdIntervalMs = holdIntervalMs;

        servo.setPosition(startPos);
    }

    public void update(boolean increaseButton, boolean decreaseButton, boolean holdButton) {
        if (increaseButton && !lastIncreaseState) {
            position = Math.min(position + stepSize, maxPos);
            servo.setPosition(position);
            increaseLastPressed = true;
            holdTimer.reset();
        }
        if (decreaseButton && !lastDecreaseState) {
            position = Math.max(position - stepSize, minPos);
            servo.setPosition(position);
            increaseLastPressed = false;
            holdTimer.reset();
        }
        if (holdButton) {
            if (holdTimer.milliseconds() >= holdIntervalMs) {
                if (increaseLastPressed) {
                    position = Math.min(position + stepSize, maxPos);
                } else {
                    position = Math.max(position - stepSize, minPos);
                }
                servo.setPosition(position);
                holdTimer.reset();
            }
        } else {
            holdTimer.reset();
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