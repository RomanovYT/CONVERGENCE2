package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.util.ElapsedTime;

public class SlewRateLimiter {
    private final double rateLimit;
    private double prevValue;
    private final ElapsedTime timer;
    private double prevTime;

    public SlewRateLimiter(double limit) {
        rateLimit = limit;
        prevValue = 0;
        prevTime = 0;
        timer = new ElapsedTime();
    }

    public double calculate(double inputValue) {
        double currentTime = timer.seconds();
        double elapsedTime = currentTime - prevTime;
        double change = inputValue - prevValue;
        double maxChange = rateLimit * elapsedTime;

        prevValue += Math.max(-maxChange, Math.min(maxChange, change));
        prevTime = currentTime;
        return prevValue;
    }
}
