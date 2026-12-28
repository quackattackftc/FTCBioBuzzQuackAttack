package org.firstinspires.ftc.teamcode.opmodes.autonomus.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * YOUR AUTONOMOUS. Edit runPath() below. The robot does each line in order.
 *
 * COMMANDS (distances in cm, angles in degrees):
 *   forward(60);             drive forward 60 cm
 *   backward(30);            drive backward 30 cm
 *   strafeLeft(40);          slide left 40 cm
 *   strafeRight(40);         slide right 40 cm
 *   move(30, 20);            diagonal: 30 cm forward + 20 cm right at once
 *   turnLeft(90);            turn left (counter-clockwise) 90 degrees
 *   turnRight(45);           turn right (clockwise) 45 degrees
 *   turnTo(0);               face the starting direction again
 *   pause(1.5);              wait 1.5 seconds
 *   setSpeed(0.5);           speed for all following drives (0.05 to 1.0)
 *   setTurnSpeed(0.4);       speed for all following turns
 *   forward(60, 0.3);        one drive at its own speed (also works on turns)
 *
 * REPEAT something N times:
 *   for (int i = 0; i < 3; i++) {
 *       forward(50);
 *       turnRight(90);
 *   }
 *
 * WANT MORE THAN ONE AUTO? Copy this file, rename the class and the
 * name = "..." below, and write a different path in it.
 */
@Autonomous(name = "My Autonomous", group = "Autonomous", preselectTeleOp = "Field-Centric Drive")
public class MyAutonomous extends AutoBase {

    // Change these numbers to change the whole path quickly.
    private static final double FIRST_DRIVE_CM = 60;
    private static final double SQUARE_SIDE_CM = 50;
    private static final int    SQUARE_REPEATS = 1;

    @Override
    protected void runPath() {
        // ===================== EDIT YOUR PATH BELOW =====================

        forward(20);

        // ===================== END OF YOUR PATH =========================
    }
}
