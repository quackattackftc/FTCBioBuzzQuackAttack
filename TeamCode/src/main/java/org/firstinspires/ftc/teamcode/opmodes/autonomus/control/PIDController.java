package org.firstinspires.ftc.teamcode.opmodes.autonomus.control;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * A PID controller with the extras that matter on a real robot:
 *
 *  - Derivative on measurement (no "kick" when the setpoint jumps), with an
 *    optional low-pass filter, or a measured rate (e.g. IMU gyro) passed in
 *    directly for the cleanest possible D term.
 *  - Integral anti-windup: clamped contribution, integral zone, and the
 *    integral is ignored after long loop stalls.
 *  - Static friction feedforward (kS) so small errors still get corrected.
 *  - Continuous input for angles, so -179 deg to +179 deg is a 2 deg move,
 *    not a 358 deg spin.
 *  - Output clamping and a tolerance / atSetpoint() check.
 *
 * Call {@link #reset()} whenever the controller has not been running (e.g. when
 * the driver takes manual control) so stale state doesn't cause a jump.
 */
public class PIDController {

    private double kP;
    private double kI;
    private double kD;
    private double kS = 0.0;

    private double maxOutput = 1.0;
    private double maxIntegralOutput = 1.0;
    private double integralZone = Double.POSITIVE_INFINITY;
    private double tolerance = 0.0;
    /** 0 = no filtering, closer to 1 = heavier filtering. */
    private double derivativeFilterGain = 0.0;

    private boolean continuous = false;
    private double continuousRange = 0.0;

    /** If a loop takes longer than this, skip integrating (robot was paused). */
    private static final double MAX_INTEGRATION_DT = 0.25;

    private double integral = 0.0;
    private double prevMeasurement = Double.NaN;
    private double filteredDerivative = 0.0;
    private double lastError = 0.0;
    private double lastOutput = 0.0;
    private boolean hasRun = false;

    private final ElapsedTime timer = new ElapsedTime();

    public PIDController(double kP, double kI, double kD) {
        setGains(kP, kI, kD);
    }

    // ------------------------------------------------------------------ config

    public PIDController setGains(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        return this;
    }

    public PIDController setStaticFeedforward(double kS) {
        this.kS = Math.abs(kS);
        return this;
    }

    public PIDController setOutputLimit(double maxOutput) {
        this.maxOutput = Math.abs(maxOutput);
        return this;
    }

    /** Limit how much output the I term alone may produce. */
    public PIDController setIntegralOutputLimit(double maxIntegralOutput) {
        this.maxIntegralOutput = Math.abs(maxIntegralOutput);
        return this;
    }

    /** Only integrate when |error| is below this. Outside it, the integral is cleared. */
    public PIDController setIntegralZone(double integralZone) {
        this.integralZone = Math.abs(integralZone);
        return this;
    }

    public PIDController setTolerance(double tolerance) {
        this.tolerance = Math.abs(tolerance);
        return this;
    }

    /** Low-pass filter for the computed derivative, 0 (off) to 0.95 (heavy). */
    public PIDController setDerivativeFilter(double gain) {
        this.derivativeFilterGain = Range.clip(gain, 0.0, 0.95);
        return this;
    }

    /** Treat input as wrapping, e.g. enableContinuousInput(-Math.PI, Math.PI) for headings. */
    public PIDController enableContinuousInput(double minInput, double maxInput) {
        this.continuous = true;
        this.continuousRange = maxInput - minInput;
        return this;
    }

    public double getP() { return kP; }
    public double getI() { return kI; }
    public double getD() { return kD; }
    public double getS() { return kS; }

    // ------------------------------------------------------------------ control

    /** Compute output, estimating the derivative from successive measurements. */
    public double calculate(double setpoint, double measurement) {
        double dt = sampleDt();
        double error = wrapError(setpoint - measurement);

        double errorRate = 0.0;
        if (hasRun && !Double.isNaN(prevMeasurement) && dt > 1e-6) {
            // Derivative on measurement: d(error)/dt = -d(measurement)/dt
            double rawRate = -wrapError(measurement - prevMeasurement) / dt;
            filteredDerivative = derivativeFilterGain * filteredDerivative
                    + (1.0 - derivativeFilterGain) * rawRate;
            errorRate = filteredDerivative;
        }
        prevMeasurement = measurement;
        return compute(error, errorRate, dt);
    }

    /**
     * Compute output using a directly measured rate of the measurement
     * (e.g. IMU angular velocity). This gives a noise-free, lag-free D term.
     */
    public double calculate(double setpoint, double measurement, double measurementRate) {
        double dt = sampleDt();
        double error = wrapError(setpoint - measurement);
        prevMeasurement = measurement;
        return compute(error, -measurementRate, dt);
    }

    private double compute(double error, double errorRate, double dt) {
        lastError = error;

        // Integral with anti-windup
        if (kI != 0.0 && Math.abs(error) < integralZone) {
            if (hasRun && dt < MAX_INTEGRATION_DT) {
                integral += error * dt;
                double maxIntegral = maxIntegralOutput / Math.abs(kI);
                integral = Range.clip(integral, -maxIntegral, maxIntegral);
            }
        } else {
            integral = 0.0;
        }

        double output = kP * error + kI * integral + kD * errorRate;
        if (Math.abs(error) > tolerance) {
            output += Math.signum(error) * kS;
        }

        hasRun = true;
        lastOutput = Range.clip(output, -maxOutput, maxOutput);
        return lastOutput;
    }

    private double sampleDt() {
        double dt = timer.seconds();
        timer.reset();
        return dt;
    }

    private double wrapError(double error) {
        if (!continuous || continuousRange <= 0.0) {
            return error;
        }
        double half = continuousRange / 2.0;
        error = (error + half) % continuousRange;
        if (error < 0) {
            error += continuousRange;
        }
        return error - half;
    }

    // ------------------------------------------------------------------ state

    /** Clear all accumulated state. Call before (re)engaging the controller. */
    public void reset() {
        integral = 0.0;
        prevMeasurement = Double.NaN;
        filteredDerivative = 0.0;
        lastError = 0.0;
        lastOutput = 0.0;
        hasRun = false;
        timer.reset();
    }

    public boolean atSetpoint() {
        return hasRun && Math.abs(lastError) <= tolerance;
    }

    public double getLastError() { return lastError; }
    public double getLastOutput() { return lastOutput; }
}
