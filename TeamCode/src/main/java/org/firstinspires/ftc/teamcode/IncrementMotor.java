package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.hardware.DcMotorEx;


public class IncrementMotor {
    private final DcMotorEx motor;
    private double velocity;
    private final double maxVel;
    private final double minVel;
    private boolean lastIncreaseState100;
    private boolean lastDecreaseState100;
    private boolean lastIncreaseState10;
    private boolean lastDecreaseState10;
    private boolean lastIncreaseState1;
    private boolean lastDecreaseState1;

    public IncrementMotor(DcMotorEx motor, double startVel, double maxVel, double minVel) {
        this.motor = motor;
        this.velocity = startVel;
        this.maxVel = maxVel;
        this.minVel = minVel;

        motor.setVelocity(startVel);
    }

    public void update(boolean increaseButton100, boolean decreaseButton100, boolean increaseButton10, boolean decreaseButton10, boolean increaseButton1, boolean decreaseButton1) {
        if (increaseButton100 && !lastIncreaseState100) {
            velocity = Math.min(velocity + 100, maxVel);
            motor.setVelocity(velocity);
        }
        if (decreaseButton100 && !lastDecreaseState100) {
            velocity = Math.max(velocity - 100, minVel);
            motor.setVelocity(velocity);
        }
        if (increaseButton10 && !lastIncreaseState10) {
            velocity = Math.min(velocity + 10, maxVel);
            motor.setVelocity(velocity);
        }
        if (decreaseButton10 && !lastDecreaseState10) {
            velocity = Math.max(velocity - 10, minVel);
            motor.setVelocity(velocity);
        }
        if (increaseButton1 && !lastIncreaseState1) {
            velocity = Math.min(velocity + 1, maxVel);
            motor.setVelocity(velocity);
        }
        if (decreaseButton1 && !lastDecreaseState1) {
            velocity = Math.max(velocity - 1, minVel);
            motor.setVelocity(velocity);
        }

        lastIncreaseState100 = increaseButton100;
        lastDecreaseState100 = decreaseButton100;
        lastIncreaseState10 = increaseButton10;
        lastDecreaseState10 = decreaseButton10;
        lastIncreaseState1 = increaseButton1;
        lastDecreaseState1 = decreaseButton1;
    }

    public void setVelocity(double targetVel) {
        velocity = Math.max(minVel, Math.min(targetVel, maxVel));
        motor.setVelocity(velocity);
    }

    // use get position for telemetry
    public double getVelocity() {
        return velocity;
    }
}