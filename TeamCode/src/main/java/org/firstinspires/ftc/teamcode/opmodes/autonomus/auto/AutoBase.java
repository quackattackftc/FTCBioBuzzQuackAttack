package org.firstinspires.ftc.teamcode.opmodes.autonomus.auto;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.control.PIDController;
import org.firstinspires.ftc.teamcode.control.SlewRateLimiter;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;

/**
 * Base class for autonomous OpModes. You don't need to edit this file:
 * make a class that extends it (like MyAutonomous) and write your path in
 * runPath() using these commands:
 *
 *   forward(cm)        backward(cm)
 *   strafeLeft(cm)     strafeRight(cm)
 *   move(forwardCm, rightCm)       diagonal moves
 *   turnLeft(degrees)  turnRight(degrees)
 *   turnTo(degrees)    face an exact direction (0 = how the robot started,
 *                      90 = left of that, -90 = right)
 *   pause(seconds)     stand still (holds heading)
 *   setSpeed(0..1)     setTurnSpeed(0..1)
 *
 * Every drive/turn can also take a speed: forward(60, 0.3).
 *
 * How it works: distance comes from the wheel encoders with a PID loop that
 * slows down smoothly at the end, while a second PID on the IMU keeps the
 * robot pointing straight. Turns are tracked from the starting heading, so
 * small errors never add up across many turns.
 */
public abstract class AutoBase extends LinearOpMode {

    protected MecanumDrive drive;

    private PIDController headingPid;
    private PIDController distancePid;
    private double targetHeading = 0.0; // radians, CCW+
    private double speed = AUTO_DEFAULT_SPEED;
    private double turnSpeed = AUTO_DEFAULT_TURN_SPEED;
    private String currentStep = "Waiting";
    private int stepNumber = 0;

    /** Write your autonomous path here. */
    protected abstract void runPath();

    @Override
    public final void runOpMode() {
        drive = new MecanumDrive(hardwareMap);

        headingPid = new PIDController(HEADING_KP, HEADING_KI, HEADING_KD)
                .setStaticFeedforward(HEADING_KS)
                .setOutputLimit(HEADING_MAX_OUTPUT)
                .setIntegralOutputLimit(HEADING_MAX_INTEGRAL_OUTPUT)
                .setIntegralZone(HEADING_INTEGRAL_ZONE_RAD)
                .setTolerance(Math.toRadians(AUTO_TURN_TOLERANCE_DEG))
                .enableContinuousInput(-Math.PI, Math.PI);

        distancePid = new PIDController(AUTO_DRIVE_KP, 0.0, AUTO_DRIVE_KD)
                .setStaticFeedforward(AUTO_DRIVE_KS)
                .setTolerance(AUTO_DRIVE_TOLERANCE_CM)
                .setDerivativeFilter(0.5);

        while (opModeInInit()) {
            drive.update();
            telemetry.addLine("Ready. Place the robot facing its starting direction.");
            telemetry.addData("Heading", "%.1f deg", Math.toDegrees(drive.getHeading()));
            telemetry.addData("Battery", "%.2f V", drive.getBatteryVoltage());
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        drive.update();
        drive.resetHeading();
        targetHeading = 0.0;

        runPath();

        drive.stop();
        currentStep = "Done";
        showStatus(0);
    }

    // ================================================================ commands

    protected void setSpeed(double newSpeed)         { speed = Range.clip(Math.abs(newSpeed), 0.05, 1.0); }
    protected void setTurnSpeed(double newTurnSpeed) { turnSpeed = Range.clip(Math.abs(newTurnSpeed), 0.05, 1.0); }

    protected void forward(double cm)                  { forward(cm, speed); }
    protected void forward(double cm, double spd)      { step("Forward " + cm + " cm");     drive(cm, 0, spd); }
    protected void backward(double cm)                 { backward(cm, speed); }
    protected void backward(double cm, double spd)     { step("Backward " + cm + " cm");    drive(-cm, 0, spd); }
    protected void strafeRight(double cm)              { strafeRight(cm, speed); }
    protected void strafeRight(double cm, double spd)  { step("Strafe right " + cm + " cm"); drive(0, cm, spd); }
    protected void strafeLeft(double cm)               { strafeLeft(cm, speed); }
    protected void strafeLeft(double cm, double spd)   { step("Strafe left " + cm + " cm");  drive(0, -cm, spd); }

    /** Drive any direction relative to the robot, e.g. move(30, 30) = diagonal forward-right. */
    protected void move(double forwardCm, double rightCm) { move(forwardCm, rightCm, speed); }
    protected void move(double forwardCm, double rightCm, double spd) {
        step("Move " + forwardCm + " fwd, " + rightCm + " right");
        drive(forwardCm, rightCm, spd);
    }

    protected void turnLeft(double degrees)              { turnLeft(degrees, turnSpeed); }
    protected void turnLeft(double degrees, double spd)  { step("Turn left " + degrees + " deg");  turnBy(degrees, spd); }
    protected void turnRight(double degrees)             { turnRight(degrees, turnSpeed); }
    protected void turnRight(double degrees, double spd) { step("Turn right " + degrees + " deg"); turnBy(-degrees, spd); }

    /** Face an exact direction: 0 = starting direction, +90 = left, -90 = right, 180 = backward. */
    protected void turnTo(double degrees)             { turnTo(degrees, turnSpeed); }
    protected void turnTo(double degrees, double spd) {
        step("Turn to " + degrees + " deg");
        targetHeading = AngleUnit.normalizeRadians(Math.toRadians(degrees));
        executeTurn(spd);
    }

    /** Stand still for this many seconds while holding heading. */
    protected void pause(double seconds) {
        step("Pause " + seconds + " s");
        headingPid.reset();
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            drive.update();
            drive.driveRobotCentric(0, 0, headingCorrection(AUTO_HEADING_CORRECTION_MAX));
            showStatus(seconds - timer.seconds());
        }
        drive.stop();
    }

    // ================================================================ internals

    private void step(String name) {
        stepNumber++;
        currentStep = name;
    }

    private void drive(double forwardCm, double rightCm, double maxSpeed) {
        double distance = Math.hypot(forwardCm, rightCm);
        if (distance < 0.01 || !opModeIsActive()) return;

        // Unit direction of travel, robot frame
        double dirForward = forwardCm / distance;
        double dirRight = rightCm / distance;
        double ticksPerCm = TICKS_PER_MOTOR_REV * GEAR_RATIO / (Math.PI * WHEEL_DIAMETER_CM);

        drive.update();
        int[] start = drive.getWheelPositions();
        distancePid.reset();
        headingPid.reset();
        SlewRateLimiter ramp = new SlewRateLimiter(AUTO_ACCEL_LIMIT);
        ramp.reset(0.0);

        double timeout = distance / AUTO_MIN_CM_PER_S + 2.0;
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime settleTimer = new ElapsedTime();
        boolean settling = false;

        while (opModeIsActive() && timer.seconds() < timeout) {
            drive.update();
            int[] now = drive.getWheelPositions();
            double fl = now[0] - start[0];
            double fr = now[1] - start[1];
            double bl = now[2] - start[2];
            double br = now[3] - start[3];

            double forwardTravel = (fl + fr + bl + br) / 4.0 / ticksPerCm * FORWARD_CALIBRATION;
            double rightTravel   = (fl - fr - bl + br) / 4.0 / ticksPerCm * STRAFE_CALIBRATION;
            double traveled = forwardTravel * dirForward + rightTravel * dirRight;

            double power = distancePid.calculate(distance, traveled);
            power = Range.clip(power, -maxSpeed, maxSpeed);
            power = ramp.calculate(power);

            double turn = headingCorrection(AUTO_HEADING_CORRECTION_MAX);
            drive.driveRobotCentric(power * dirForward, power * dirRight, turn);

            double remaining = distance - traveled;
            if (Math.abs(remaining) < AUTO_DRIVE_TOLERANCE_CM) {
                if (!settling) {
                    settling = true;
                    settleTimer.reset();
                } else if (settleTimer.seconds() > AUTO_SETTLE_TIME_S) {
                    break;
                }
            } else {
                settling = false;
            }
            showStatus(remaining);
        }
        drive.stop();
    }

    /** Relative turn. Big turns are split so the robot always goes the way you asked. */
    private void turnBy(double degrees, double maxSpeed) {
        double remaining = degrees;
        while (Math.abs(remaining) > 1e-6 && opModeIsActive()) {
            double chunk = Math.copySign(Math.min(Math.abs(remaining), 170.0), remaining);
            targetHeading = AngleUnit.normalizeRadians(targetHeading + Math.toRadians(chunk));
            executeTurn(maxSpeed);
            remaining -= chunk;
        }
    }

    private void executeTurn(double maxSpeed) {
        if (!opModeIsActive()) return;
        headingPid.reset();
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime settleTimer = new ElapsedTime();
        boolean settling = false;
        double tolerance = Math.toRadians(AUTO_TURN_TOLERANCE_DEG);

        while (opModeIsActive() && timer.seconds() < AUTO_TURN_TIMEOUT_S) {
            drive.update();
            double turn = headingCorrection(maxSpeed);
            drive.driveRobotCentric(0, 0, turn);

            double error = headingPid.getLastError();
            if (Math.abs(error) < tolerance) {
                if (!settling) {
                    settling = true;
                    settleTimer.reset();
                } else if (settleTimer.seconds() > AUTO_SETTLE_TIME_S) {
                    break;
                }
            } else {
                settling = false;
            }
            showStatus(Math.toDegrees(error));
        }
        drive.stop();
    }

    /** Turn power (CW+) that points the robot at targetHeading. */
    private double headingCorrection(double limit) {
        double correction = headingPid.calculate(targetHeading, drive.getHeading(), drive.getHeadingVelocity());
        return Range.clip(-correction * drive.getVoltageCompensation(), -limit, limit);
    }

    private void showStatus(double remaining) {
        telemetry.addData("Step", "%d: %s", stepNumber, currentStep);
        telemetry.addData("Remaining", "%.1f", remaining);
        telemetry.addData("Heading", "%.1f deg (target %.1f)",
                Math.toDegrees(drive.getHeading()), Math.toDegrees(targetHeading));
        telemetry.addData("Battery", "%.2f V", drive.getBatteryVoltage());
        telemetry.update();
    }
}
