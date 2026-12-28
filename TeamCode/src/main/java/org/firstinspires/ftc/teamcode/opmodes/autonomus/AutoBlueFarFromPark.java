package org.firstinspires.ftc.teamcode.opmodes.autonomus;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "Blue Far From Park (Encoder)", group = "Autonomous")
public class AutoBlueFarFromPark extends LinearOpMode {
    // Robot Physical Constants - Adjust to match your hardware
    private static final double TICKS_PER_REV = 537.7;     // goBILDA 312 RPM motor
    private static final double WHEEL_DIAMETER_CM = 10.4;  // 104 mm Mecanum wheel
    private static final double STRAFE_CORRECTION = 1.1;   // Compensate for Mecanum strafe slippage
    private static final double DEFAULT_POWER = 1;

    private static final double TICKS_PER_CM =
            TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_CM);

    private DcMotor fl, fr, bl, br;

    @Override
    public void runOpMode() {
        // Initialize motors from hardware map
        fl = hardwareMap.get(DcMotor.class, "left_front");
        fr = hardwareMap.get(DcMotor.class, "right_front");
        bl = hardwareMap.get(DcMotor.class, "left_back");
        br = hardwareMap.get(DcMotor.class, "right_back");

        // Reverse left side motors so positive power moves forward
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);

        // Configure motor behaviors
        DcMotor[] motors = {fl, fr, bl, br};
        for (DcMotor m : motors) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }

        telemetry.addData("Status", "Initialized and Encoders Reset");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Autonomous routine steps
        forward(30);
        left(50);
        forward(60);
        left(20);

        telemetry.addData("Status", "Autonomous Routine Complete");
        telemetry.update();
    }

    public void forward(double cm) {
        int t = (int) Math.round(cm * TICKS_PER_CM);
        move(t, t, t, t, "Forward " + cm + "cm");
    }

    public void backward(double cm) {
        int t = (int) Math.round(cm * TICKS_PER_CM);
        move(-t, -t, -t, -t, "Backward " + cm + "cm");
    }

    public void left(double cm) {
        int t = (int) Math.round(cm * TICKS_PER_CM * STRAFE_CORRECTION);
        move(-t, t, t, -t, "Strafe Left " + cm + "cm");
    }

    public void right(double cm) {
        int t = (int) Math.round(cm * TICKS_PER_CM * STRAFE_CORRECTION);
        move(t, -t, -t, t, "Strafe Right " + cm + "cm");
    }

    public void turnLeft(double degrees) {
        // Approximate turn using ticks per degree (requires tuning wheel base)
        double trackWidthCm = 35.0; // Estimate wheel base width
        double arcCm = (Math.PI * trackWidthCm) * (degrees / 360.0);
        int t = (int) Math.round(arcCm * TICKS_PER_CM);
        move(-t, t, -t, t, "Turn Left " + degrees + "deg");
    }

    public void turnRight(double degrees) {
        turnLeft(-degrees);
    }

    private void move(int flT, int frT, int blT, int brT, String actionName) {
        if (!opModeIsActive() || isStopRequested()) return;

        DcMotor[] motors = {fl, fr, bl, br};
        int[] deltaTicks = {flT, frT, blT, brT};
        int[] targetPositions = new int[4];

        for (int i = 0; i < 4; i++) {
            targetPositions[i] = motors[i].getCurrentPosition() + deltaTicks[i];
            motors[i].setTargetPosition(targetPositions[i]);
            motors[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motors[i].setPower(DEFAULT_POWER);
        }

        // Dynamic timeout based on maximum target tick count (min 2 seconds, scale with distance)
        int maxTicks = Math.max(Math.abs(flT), Math.max(Math.abs(frT), Math.max(Math.abs(blT), Math.abs(brT))));
        double estimatedSeconds = Math.max(2.0, (maxTicks / (TICKS_PER_REV * 2.0)) + 1.0);
        long endTime = System.currentTimeMillis() + (long) (estimatedSeconds * 1000);

        // Wait until all motors reach target or timeout occurs
        while (opModeIsActive() && !isStopRequested() && System.currentTimeMillis() < endTime
                && (fl.isBusy() && fr.isBusy() && bl.isBusy() && br.isBusy())) {

            telemetry.addData("Action", actionName);
            telemetry.addData("FL Pos", "%d / %d", fl.getCurrentPosition(), targetPositions[0]);
            telemetry.addData("FR Pos", "%d / %d", fr.getCurrentPosition(), targetPositions[1]);
            telemetry.addData("BL Pos", "%d / %d", bl.getCurrentPosition(), targetPositions[2]);
            telemetry.addData("BR Pos", "%d / %d", br.getCurrentPosition(), targetPositions[3]);
            telemetry.update();

            idle();
        }

        // Stop all motors
        for (DcMotor m : motors) {
            m.setPower(0);
        }

        // Mechanical settling pause
        sleep(100);
    }
}
