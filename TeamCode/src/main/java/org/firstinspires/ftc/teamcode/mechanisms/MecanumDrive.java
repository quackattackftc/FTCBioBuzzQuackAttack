package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.function.DoubleSupplier;

public class MecanumDrive {
    private DcMotor frontLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backLeftMotor;
    private DcMotor backRightMotor;

    public void init(HardwareMap hardwareMap) {
        frontLeftMotor = hardwareMap.dcMotor.get("left_front");
        frontRightMotor = hardwareMap.dcMotor.get("right_front");
        backLeftMotor = hardwareMap.dcMotor.get("left_back");
        backRightMotor = hardwareMap.dcMotor.get("right_back");

        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void setPowers(double frontLeftPower, double frontRightPower,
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

    private void stop() {
        setPowers(0, 0, 0, 0);
    }

    // Thanks to FTC16072 for sharing this code!!
    private void drive(double forward, double right, double rotate) {
        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backLeftPower = forward - right + rotate;
        double backRightPower = forward + right - rotate;

        setPowers(frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }

    private void driveFieldRelative(double forward, double right, double rotate, double robotAngleRadians) {
        // convert to polar
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(forward, right);
        // rotate angle
        theta = AngleUnit.normalizeRadians(theta - robotAngleRadians);

        // convert back to cartesian
        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);

        drive(newForward, newRight, rotate);
    }

    /**
     * Continuously drives robot-relatively using live suppliers until interrupted or cancelled.
     * Schedule once (e.g. in start()), not every loop(), so Ivy doesn't override and call stop() each cycle.
     */
    public Command driveCommand(DoubleSupplier forward, DoubleSupplier right, DoubleSupplier rotate) {
        return Command.build()
                .setExecute(() -> drive(forward.getAsDouble(), right.getAsDouble(), rotate.getAsDouble()))
                .setEnd(endCondition -> stop())
                .requiring(this);
    }

    /**
     * Continuously drives field-relatively using live suppliers until interrupted or cancelled.
     * Reads robotAngleRadians once per cycle. Schedule once (e.g. in start()), not every loop().
     */
    public Command driveFieldRelativeCommand(DoubleSupplier forward, DoubleSupplier right,
                                              DoubleSupplier rotate, DoubleSupplier robotAngleRadians) {
        return Command.build()
                .setExecute(() -> driveFieldRelative(
                        forward.getAsDouble(),
                        right.getAsDouble(),
                        rotate.getAsDouble(),
                        robotAngleRadians.getAsDouble()))
                .setEnd(endCondition -> stop())
                .requiring(this);
    }
}
