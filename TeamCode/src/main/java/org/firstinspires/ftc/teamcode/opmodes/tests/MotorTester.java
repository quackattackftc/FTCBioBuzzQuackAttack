package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Dynamically discovers every configured DcMotor in the active FTC robot
 * configuration so you can test whichever Control Hub (or Expansion Hub)
 * connector a motor is plugged into without hardcoding motor names.
 *
 * Controls (Game+pad 1):
 *   D-Pad Left / Right : Switch between configured motors
 *   Left Stick Y       : Variable power (up = forward, down = reverse)
 *   A / B (hold)       : Gentle constant test power (+0.30 / -0.30)
 *   X                  : Reset selected motor's encoder to 0
 *   Y                  : Toggle direction (FORWARD / REVERSE)
 */
@TeleOp(name = "Motor Tester", group = "Tests")
public class MotorTester extends LinearOpMode {

    private static final double STICK_DEADBAND = 0.05;
    private static final double TEST_BUTTON_POWER = 0.30;

    private static class MotorEntry {
        final String name;
        final DcMotor motor;
        final int port;
        final String controllerName;

        MotorEntry(String name, DcMotor motor, String controllerName) {
            this.name = name;
            this.motor = motor;
            this.port = motor.getPortNumber();
            this.controllerName = controllerName;
        }
    }

    @Override
    public void runOpMode() {
        List<MotorEntry> motors = discoverMotors();

        if (motors.isEmpty()) {
            telemetry.addLine("No DcMotors found in the active robot configuration.");
            telemetry.addLine("Add motors to ports 0-3 in Driver Station > Configure Robot, then re-run.");
            telemetry.update();
            waitForStart();
            return;
        }

        // Start every motor stopped in RUN_WITHOUT_ENCODER so testing works even without encoder cables
        for (MotorEntry entry : motors) {
            entry.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            entry.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            entry.motor.setPower(0.0);
        }

        int selectedIndex = 0;
        boolean prevLeft = false;
        boolean prevRight = false;
        boolean prevX = false;
        boolean prevY = false;

        telemetry.addData("Status", "Ready (%d motor(s) found)", motors.size());
        telemetry.addLine("Press PLAY to begin testing.");
        for (MotorEntry entry : motors) {
            telemetry.addData("  Port " + entry.port, "%s (%s)", entry.name, entry.controllerName);
        }
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean curLeft = gamepad1.dpad_left;
            boolean curRight = gamepad1.dpad_right;
            boolean curX = gamepad1.x;
            boolean curY = gamepad1.y;

            MotorEntry active = motors.get(selectedIndex);

            // Switch selected motor (stop the previous one first)
            if (curRight && !prevRight) {
                active.motor.setPower(0.0);
                selectedIndex = (selectedIndex + 1) % motors.size();
                active = motors.get(selectedIndex);
            } else if (curLeft && !prevLeft) {
                active.motor.setPower(0.0);
                selectedIndex = (selectedIndex - 1 + motors.size()) % motors.size();
                active = motors.get(selectedIndex);
            }

            // Reset encoder on X press
            if (curX && !prevX) {
                active.motor.setPower(0.0);
                active.motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                active.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }

            // Toggle direction on Y press
            if (curY && !prevY) {
                DcMotorSimple.Direction nextDir =
                        active.motor.getDirection() == DcMotorSimple.Direction.FORWARD
                                ? DcMotorSimple.Direction.REVERSE
                                : DcMotorSimple.Direction.FORWARD;
                active.motor.setDirection(nextDir);
            }

            // Compute commanded power
            double stickPower = -gamepad1.left_stick_y;
            if (Math.abs(stickPower) < STICK_DEADBAND) {
                stickPower = 0.0;
            }

            double power;
            if (gamepad1.a) {
                power = TEST_BUTTON_POWER;
            } else if (gamepad1.b) {
                power = -TEST_BUTTON_POWER;
            } else {
                power = stickPower;
            }

            active.motor.setPower(power);

            // Live telemetry
            telemetry.addData("Selected", "%d / %d", selectedIndex + 1, motors.size());
            telemetry.addData("Motor Name", active.name);
            telemetry.addData("Port (Connector)", active.port);
            telemetry.addData("Controller", active.controllerName);
            telemetry.addData("Direction", active.motor.getDirection());
            telemetry.addData("Power", "%.2f", power);
            telemetry.addData("Encoder Ticks", active.motor.getCurrentPosition());
            telemetry.addLine();
            telemetry.addLine("D-Pad L/R: Switch | Stick Y: Drive | A/B: +/-0.30");
            telemetry.addLine("X: Reset Encoder | Y: Toggle Direction");
            telemetry.update();

            prevLeft = curLeft;
            prevRight = curRight;
            prevX = curX;
            prevY = curY;
        }

        // Safety stop all motors when OpMode ends
        for (MotorEntry entry : motors) {
            entry.motor.setPower(0.0);
        }
    }

    private List<MotorEntry> discoverMotors() {
        List<MotorEntry> list = new ArrayList<>();
        for (Map.Entry<String, DcMotor> entry : hardwareMap.dcMotor.entrySet()) {
            DcMotor motor = entry.getValue();
            String controllerName = resolveControllerName(motor);
            list.add(new MotorEntry(entry.getKey(), motor, controllerName));
        }

        list.sort(Comparator
                .comparing((MotorEntry m) -> m.controllerName)
                .thenComparingInt(m -> m.port)
                .thenComparing(m -> m.name));
        return list;
    }

    private String resolveControllerName(DcMotor motor) {
        try {
            Set<String> names = hardwareMap.getNamesOf(motor.getController());
            if (!names.isEmpty()) {
                return names.iterator().next();
            }
        } catch (Exception ignored) {
            // Fallback below if the controller has no registered name
        }
        return motor.getController().getClass().getSimpleName();
    }
}