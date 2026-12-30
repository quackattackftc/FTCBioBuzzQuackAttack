package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class MecanumDrive {
    static final double MOTOR_TICKS_PER_REV = 537.7;
    static final double GEAR_RATIO = 312.0 / 465.0; // Overdrive from motor to wheel
    static final double WHEEL_DIAMETER_INCHES = 104.0 / 25.4; // 104mm converted to inches
    static final double TICKS_PER_INCH = (MOTOR_TICKS_PER_REV * GEAR_RATIO) / (WHEEL_DIAMETER_INCHES * Math.PI);
    double STRAFE_MULTIPLIER = 1.1;
    private final DcMotor frontLeftMotor;
    private final DcMotor frontRightMotor;
    private final DcMotor backLeftMotor;
    private final DcMotor backRightMotor;

    public MecanumDrive(HardwareMap hardwareMap) {
        frontLeftMotor = hardwareMap.dcMotor.get("left_front");
        frontRightMotor = hardwareMap.dcMotor.get("right_front");
        backLeftMotor = hardwareMap.dcMotor.get("left_back");
        backRightMotor = hardwareMap.dcMotor.get("right_back");

        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);

        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setPowers(double frontLeftPower, double frontRightPower,
                           double backLeftPower, double backRightPower) {

        double maxSpeed = 1.0;
        maxSpeed = Math.max(maxSpeed, Math.abs(frontLeftPower));
        maxSpeed = Math.max(maxSpeed, Math.abs(frontRightPower));
        maxSpeed = Math.max(maxSpeed, Math.abs(backLeftPower));
        maxSpeed = Math.max(maxSpeed, Math.abs(backRightPower));

        frontLeftPower /= maxSpeed;
        frontRightPower /= maxSpeed;
        backLeftPower /= maxSpeed;
        backRightPower /= maxSpeed;

        frontLeftMotor.setPower(frontLeftPower);
        frontRightMotor.setPower(frontRightPower);
        backLeftMotor.setPower(backLeftPower);
        backRightMotor.setPower(backRightPower);
    }

    public void stop() {
        setPowers(0, 0, 0, 0);
    }

    public boolean isBusy() {
        return frontLeftMotor.isBusy() || frontRightMotor.isBusy() ||
                backLeftMotor.isBusy() || backRightMotor.isBusy();
    }

    public void simpleDrive(double forward, double right, double rotate) {
        if (frontLeftMotor.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backLeftPower = forward - right + rotate;
        double backRightPower = forward + right - rotate;

        setPowers(frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }

    public void driveFieldRelative(double forward, double right, double rotate, double robotAngleRadians) {
        // convert to polar
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(forward, right);
        // rotate angle
        theta = AngleUnit.normalizeRadians(theta - robotAngleRadians);

        // convert back to cartesian
        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);

        simpleDrive(newForward, newRight, rotate);
    }
    public void driveToPosition(double forwardInches, double strafeInches, double speed) {
        double safeSpeed = Math.abs(speed);
        this.frontRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        this.frontLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        this.backLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        this.backRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        int forwardTicks = (int) (forwardInches * TICKS_PER_INCH);
        int strafeTicks = (int) (strafeInches * TICKS_PER_INCH * this.STRAFE_MULTIPLIER);

        frontLeftMotor.setTargetPosition(forwardTicks + strafeTicks);
        backLeftMotor.setTargetPosition(forwardTicks - strafeTicks);
        frontRightMotor.setTargetPosition(forwardTicks - strafeTicks);
        backRightMotor.setTargetPosition(forwardTicks + strafeTicks);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backRightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        setPowers(safeSpeed, safeSpeed, safeSpeed, safeSpeed);
    }
}
