package org.firstinspires.ftc.teamcode.opmodes.autonomus;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Autonomous: Blue Alliance, starting close to the Blue Loading Zone and driving to park.
 */
@Autonomous(name = "Blue Close To Park", group = "BIOBUZZ")
public class AutoBlueCloseToPark extends LinearOpMode {
    private static final double TICKS_PER_REV = 537.7;
    private static final double WHEEL_DIAMETER_CM = 10.4;
    private static final double DEFAULT_POWER = 0.5;

    private static final double TICKS_PER_CM =
            TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_CM);

    private DcMotor fl, fr, bl, br;

    @Override
    public void runOpMode() {
        fl = hardwareMap.get(DcMotor.class, "left_front");
        fr = hardwareMap.get(DcMotor.class, "right_front");
        bl = hardwareMap.get(DcMotor.class, "left_back");
        br = hardwareMap.get(DcMotor.class, "right_back");

        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{fl, fr, bl, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Drive forward ~60cm into park zone
        forward(60);

        telemetry.addData("Status", "Park Complete");
        telemetry.update();
    }

    private void forward(double cm) {
        if (!opModeIsActive() || isStopRequested()) return;

        int target = (int) Math.round(cm * TICKS_PER_CM);
        DcMotor[] motors = {fl, fr, bl, br};

        for (DcMotor m : motors) {
            m.setTargetPosition(m.getCurrentPosition() + target);
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            m.setPower(DEFAULT_POWER);
        }

        while (opModeIsActive() && !isStopRequested() && (fl.isBusy() && fr.isBusy() && bl.isBusy() && br.isBusy())) {
            idle();
        }

        for (DcMotor m : motors) {
            m.setPower(0);
        }
    }
}
