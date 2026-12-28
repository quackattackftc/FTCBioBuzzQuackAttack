package org.firstinspires.ftc.teamcode.opmodes.autonomus.control;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Limits how fast a value may grow in magnitude (units per second).
 * Moving toward zero is never limited, so the robot still stops instantly
 * when the driver lets go of the stick.
 */
public class SlewRateLimiter {

    private double rateLimit;
    private double value = 0.0;
    private final ElapsedTime timer = new ElapsedTime();

    public SlewRateLimiter(double rateLimitPerSecond) {
        this.rateLimit = Math.abs(rateLimitPerSecond);
    }

    public void setRateLimit(double rateLimitPerSecond) {
        this.rateLimit = Math.abs(rateLimitPerSecond);
    }

    public double calculate(double input) {
        double dt = Math.min(timer.seconds(), 0.1); // cap so a loop stall can't jump
        timer.reset();

        boolean slowingDown = Math.abs(input) < Math.abs(value)
                && Math.signum(input) != -Math.signum(value);
        if (slowingDown) {
            value = input;
        } else {
            double maxDelta = rateLimit * dt;
            value += Range.clip(input - value, -maxDelta, maxDelta);
        }
        return value;
    }

    public void reset(double newValue) {
        value = newValue;
        timer.reset();
    }
}
