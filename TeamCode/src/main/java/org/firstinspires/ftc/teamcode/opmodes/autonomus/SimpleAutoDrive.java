package org.firstinspires.ftc.teamcode.opmodes.autonomus;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;

@Autonomous(name="SimpleAutoDrive", group="autonomus")
public class SimpleAutoDrive extends OpMode {
    private MecanumDrive drive;
    // Define sequential autonomous steps
    private enum AutoState {
        DRIVE_FORWARD,
        STRAFE_RIGHT,
        DONE
    }
    private AutoState currentState = AutoState.DRIVE_FORWARD;

    @Override
    public void init() {
        // Initialize mechanism inside init() so hardwareMap is ready
        drive = new MecanumDrive(hardwareMap);
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void start() {
        // Trigger Step 1 ONCE when Play is pressed
        currentState = AutoState.DRIVE_FORWARD;
        drive.driveToPosition(24.0, 0.0, 0.5); // Drive forward 24 inches at 50% speed
    }

    @Override
    public void loop() {
        switch (currentState) {
            case DRIVE_FORWARD:
                // Wait until Step 1 finishes
                if (!drive.isBusy()) {
                    // Transition to Step 2 and command it ONCE
                    currentState = AutoState.STRAFE_RIGHT;
                    drive.driveToPosition(0.0, 12.0, 0.5); // Strafe right 12 inches at 50% speed
                }
                break;

            case STRAFE_RIGHT:
                // Wait until Step 2 finishes
                if (!drive.isBusy()) {
                    // Transition to DONE and stop motors
                    currentState = AutoState.DONE;
                    drive.stop();
                }
                break;

            case DONE:
                // Do nothing; stay stopped until the 30-second timer ends
                break;
        }

        // Display live progress on the Driver Station
        telemetry.addData("Current State", currentState);
        telemetry.addData("Is Busy", drive.isBusy());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drive != null) {
            drive.stop();
        }
    }
}