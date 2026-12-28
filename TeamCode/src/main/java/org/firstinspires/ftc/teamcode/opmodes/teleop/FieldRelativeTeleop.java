package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;

@TeleOp(name = "Field Relative TeleOp", group = "TeleOp")
public class FieldRelativeTeleop extends OpMode {
    // Tune these velocities (ticks per second) for your motors
    private static final double INTAKE_VELOCITY = 15000.0;
    private static final double TRANSFER_VELOCITY = 15000.0;
    private static final double SHOOTER_VELOCITY = 35000.0;

    private final MecanumDrive drive = new MecanumDrive();
    private final Intake intake = new Intake();
    private final Transfer transfer = new Transfer();
    private final Shooter shooter = new Shooter();
    private IMU imu;

    @Override
    public void init() {
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        transfer.init(hardwareMap);
        shooter.init(hardwareMap);

        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot revHubOrientationOnRobot =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP);

        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));
    }

    @Override
    public void loop() {
        // Drive field relative
        double forward = gamepad1.left_stick_y;
        double right = -gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;
        double robotAngleRadians = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        drive.driveFieldRelative(forward, right, rotate, robotAngleRadians);

        // Hold A: intake + transfer. Hold B: outtake + out_transfer.
        if (gamepad1.a) {
            intake.intake(INTAKE_VELOCITY);
            transfer.transfer(TRANSFER_VELOCITY);
        } else if (gamepad1.b) {
            intake.outtake(INTAKE_VELOCITY);
            transfer.outTransfer(TRANSFER_VELOCITY);
        } else {
            intake.stop();
            transfer.stop();
        }

        // Hold X: shooter
        if (gamepad1.x) {
            shooter.shoot(SHOOTER_VELOCITY);
        } else {
            shooter.stop();
        }
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        transfer.stop();
        shooter.stop();
    }
}
