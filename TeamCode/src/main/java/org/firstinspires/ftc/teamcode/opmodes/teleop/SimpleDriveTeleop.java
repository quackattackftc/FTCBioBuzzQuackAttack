package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
@TeleOp(name="Simple Mecanum Drive", group="Teleop")
public class SimpleDriveTeleop extends OpMode {
        // might need to tune this
        private static final double INTAKE_VELOCITY = 15000.0;
        private static final double TRANSFER_VELOCITY = 15000.0;
        private static final double SHOOTER_VELOCITY = 35000.0;

        private final MecanumDrive drive = new MecanumDrive();
        private final Intake intake = new Intake();
        private final Transfer transfer = new Transfer();
        private final Shooter shooter = new Shooter();

        @Override
        public void init() {
            drive.init(hardwareMap);
            intake.init(hardwareMap);
            transfer.init(hardwareMap);
            shooter.init(hardwareMap);
        }

        @Override
        public void loop() {
            // Drive robot centric
            double forward = gamepad1.left_stick_y;
            double right = -gamepad1.left_stick_x;
            double rotate = gamepad1.right_stick_x;

            drive.drive(forward, right, rotate);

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
