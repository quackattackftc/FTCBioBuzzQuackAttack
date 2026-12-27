package org.firstinspires.ftc.teamcode.opmodes.tests;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Servo Tester", group = "Tests")
public class ServoTester extends OpMode {

    private Servo testServo;
    private double targetPosition = 0.5;

    // Step sizes for manual adjustment
    private static final double COARSE_STEP = 0.05;
    private static final double FINE_STEP = 0.005;

    // Edge-detection booleans so holding a button doesn't skyrocket the value
    private boolean dpadUpLast = false;
    private boolean dpadDownLast = false;
    private boolean rightBumperLast = false;
    private boolean leftBumperLast = false;

    @Override
    public void init() {
        // Make sure "test_servo" matches your Robot Controller configuration name
        testServo = hardwareMap.get(Servo.class, "test_servo");

        // Uncomment the line below if your servo moves backwards from what you expect
        // testServo.setDirection(Servo.Direction.REVERSE);

        telemetry.addData("Status", "Initialized. Ready to test.");
        telemetry.addData("Starting Position", targetPosition);
    }

    @Override
    public void start() {
        // Move to the initial neutral position when Play is pressed
        testServo.setPosition(targetPosition);
    }

    @Override
    public void loop() {
        // --- Coarse Adjustments (D-Pad Up / Down) ---
        if (gamepad1.dpad_up && !dpadUpLast) {
            targetPosition += COARSE_STEP;
        }
        if (gamepad1.dpad_down && !dpadDownLast) {
            targetPosition -= COARSE_STEP;
        }

        // --- Fine Adjustments (Right / Left Bumpers) ---
        if (gamepad1.right_bumper && !rightBumperLast) {
            targetPosition += FINE_STEP;
        }
        if (gamepad1.left_bumper && !leftBumperLast) {
            targetPosition -= FINE_STEP;
        }

        // --- Quick Presets (A, B, X) ---
        if (gamepad1.a) {
            targetPosition = 0.0;
        } else if (gamepad1.x) {
            targetPosition = 0.5;
        } else if (gamepad1.b) {
            targetPosition = 1.0;
        }

        // Update button states for the next loop
        dpadUpLast = gamepad1.dpad_up;
        dpadDownLast = gamepad1.dpad_down;
        rightBumperLast = gamepad1.right_bumper;
        leftBumperLast = gamepad1.left_bumper;

        // Clamp position safely between 0.0 and 1.0
        targetPosition = Range.clip(targetPosition, 0.0, 1.0);

        // Apply position to the servo
        testServo.setPosition(targetPosition);

        // --- Telemetry Output ---
        telemetry.addData("Target Position", "%.3f", targetPosition);
        telemetry.addData("Actual Commanded", "%.3f", testServo.getPosition());
        telemetry.addLine("--------------------------------");
        telemetry.addLine("D-Pad Up/Down : +/- 0.05 (Coarse)");
        telemetry.addLine("Bumpers R/L   : +/- 0.005 (Fine)");
        telemetry.addLine("Presets       : A = 0.0 | X = 0.5 | B = 1.0");
    }
}