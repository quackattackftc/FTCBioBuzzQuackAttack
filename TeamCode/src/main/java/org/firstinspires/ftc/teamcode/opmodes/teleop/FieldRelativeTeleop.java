package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;

@TeleOp()
public class FieldRelativeTeleop extends OpMode {
    // Tune these velocities (ticks per second) for your motors
    private static final double INTAKE_VELOCITY = 1500.0;
    private static final double TRANSFER_VELOCITY = 1500.0;
    private static final double SHOOTER_VELOCITY = 2000.0;

    private final MecanumDrive drive = new MecanumDrive();
    private final Intake intake = new Intake();
    private final Transfer transfer = new Transfer();
    private final Shooter shooter = new Shooter();
    private IMU imu;

    private Command intakeAndTransfer;
    private Command outtakeAndOutTransfer;
    private Command shootCommand;

    @Override
    public void init() {
        Scheduler.reset();
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        transfer.init(hardwareMap);
        shooter.init(hardwareMap);

        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot revHubOrientationOnRobot =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);

        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));

        intakeAndTransfer = parallel(
                intake.intake(INTAKE_VELOCITY),
                transfer.transfer(TRANSFER_VELOCITY)
        );
        outtakeAndOutTransfer = parallel(
                intake.outtake(INTAKE_VELOCITY),
                transfer.outTransfer(TRANSFER_VELOCITY)
        );
        shootCommand = shooter.shoot(SHOOTER_VELOCITY);
    }

    @Override
    public void start() {
        schedule(drive.driveFieldRelativeCommand(
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x, // fix for strafing incorrect
                () -> gamepad1.right_stick_x,
                () -> imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)
        ));
    }

    @Override
    public void loop() {
        // Hold A: intake + transfer. Hold B: outtake + out_transfer.
        // Using else-if prevents both commands from overriding each other if A and B are held together.
        if (gamepad1.a) {
            if (!Scheduler.isScheduled(intakeAndTransfer)) {
                schedule(intakeAndTransfer);
            }
        } else if (gamepad1.b) {
            if (!Scheduler.isScheduled(outtakeAndOutTransfer)) {
                schedule(outtakeAndOutTransfer);
            }
        } else {
            if (Scheduler.isScheduled(intakeAndTransfer)) {
                Scheduler.cancel(intakeAndTransfer);
            }
            if (Scheduler.isScheduled(outtakeAndOutTransfer)) {
                Scheduler.cancel(outtakeAndOutTransfer);
            }
        }

        // Hold X: shooter (independent of intake/transfer/drive)
        /*
        if (gamepad1.x) {
            if (!Scheduler.isScheduled(shootCommand)) {
                schedule(shootCommand);
            }
        } else if (Scheduler.isScheduled(shootCommand)) {
            Scheduler.cancel(shootCommand);
        }

        Scheduler.execute();

         */
    }

    @Override
    public void stop() {
        Scheduler.reset();
    }
}
