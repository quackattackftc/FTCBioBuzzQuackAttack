package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;

@TeleOp()
public class FieldRelativeMecanumDriveOpMode extends OpMode {
    MecanumDrive drive = new MecanumDrive();
    IMU imu;
    IMU.Parameters imuParameters;

    // PD heading-hold constants (tune kP for snap, kD to stop rotational glide)
    private static final double kP = 0.4;
    private static final double kD = 0.035;
    private static final double ROTATE_DEADBAND = 0.05;

    ElapsedTime loopTimer = new ElapsedTime();
    double targetHeading = 0.0;
    double lastError = 0.0;

    boolean imuInitialized = false;
    boolean lastTriangle = false;
    long lastAcquisitionTime = 0;

    @Override
    public void init() {
        drive.init(hardwareMap);
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot revHubOrientationOnRobot =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP);

        imuParameters = new IMU.Parameters(revHubOrientationOnRobot);
        imuInitialized = imu.initialize(imuParameters);
    }

    @Override
    public void start() {
        loopTimer.reset();
        lastError = 0.0;
        targetHeading = getRobotYawRadians();
    }

    private double getRobotYawRadians() {
        Orientation orientation = imu.getRobotOrientation(
                AxesReference.INTRINSIC,
                AxesOrder.ZYX,
                AngleUnit.RADIANS
        );

        boolean imuUpdating = orientation.acquisitionTime != 0
                && orientation.acquisitionTime != lastAcquisitionTime;
        lastAcquisitionTime = orientation.acquisitionTime;

        telemetry.addData("IMU Init OK", imuInitialized);
        telemetry.addData("IMU Updating", imuUpdating);
        telemetry.addData("IMU Yaw (deg)", "%.2f", Math.toDegrees(orientation.firstAngle));
        telemetry.addData("IMU Pitch (deg)", "%.2f", Math.toDegrees(orientation.secondAngle));
        telemetry.addData("IMU Roll (deg)", "%.2f", Math.toDegrees(orientation.thirdAngle));

        return orientation.firstAngle;
    }

    private double computeHeadingHoldPD(double target, double current, double dt) {
        double error = AngleUnit.normalizeRadians(target - current);
        double derivative = (dt > 0) ? AngleUnit.normalizeRadians(error - lastError) / dt : 0.0;
        lastError = error;

        // Negated because +rotate turns clockwise while +yaw is counter-clockwise;
        // remove the minus sign if your robot turns counter-clockwise on +rotate.
        double output = -(kP * error + kD * derivative);

        telemetry.addData("Target Heading (deg)", "%.2f", Math.toDegrees(target));
        telemetry.addData("Heading Error (deg)", "%.2f", Math.toDegrees(error));
        telemetry.addData("PD Rotate", "%.3f", output);

        return Range.clip(output, -1.0, 1.0);
    }

    private void driveFieldRelative(double forward, double right, double rotate, double dt) {
        double robotAngle = getRobotYawRadians();

        // Deadband small translation stick noise
        if (Math.hypot(forward, right) < 0.05) {
            forward = 0;
            right = 0;
        }

        // If driver is actively turning, pass stick input and update target heading;
        // otherwise use the PD loop to hold heading and damp rotational glide.
        double finalRotate;
        if (Math.abs(rotate) > ROTATE_DEADBAND) {
            finalRotate = rotate;
            targetHeading = robotAngle;
            lastError = 0.0;
        } else {
            finalRotate = computeHeadingHoldPD(targetHeading, robotAngle, dt);
        }

        // Convert to polar, rotate by robot heading, convert back to cartesian
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(forward, right);
        theta = AngleUnit.normalizeRadians(theta - robotAngle);

        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);

        drive.drive(newForward, newRight, finalRotate);
    }

    @Override
    public void loop() {
        double dt = loopTimer.seconds();
        loopTimer.reset();

        double forward = -gamepad1.left_stick_y;
        double right = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        // Edge-detected yaw reset
        boolean trianglePressed = gamepad1.triangle;
        if (trianglePressed && !lastTriangle) {
            imu.resetYaw();
            targetHeading = 0.0;
            lastError = 0.0;
        }
        lastTriangle = trianglePressed;

        driveFieldRelative(forward, right, rotate, dt);
    }
}