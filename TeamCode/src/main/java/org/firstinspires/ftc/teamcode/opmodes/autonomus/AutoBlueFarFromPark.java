package org.firstinspires.ftc.teamcode.opmodes.autonomus;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Simple BIOBUZZ (2026-2027) autonomous: Blue Alliance, starting far from the
 * Blue Loading Zone (tile F2) near the Blue Garden (tile F6), and driving to park.
 *
 * Pedro Pathing coordinates (141.5 x 141.5 in field, origin at bottom-left tile A1):
 * - Blue Loading Zone: tile F2 (x ≈ 118–141.5, y ≈ 24–47)
 * - Start: tile F6 against the right perimeter wall (adjust x/y for your robot size)
 */
@Autonomous(name = "Blue Far From Park", group = "BIOBUZZ")
public class AutoBlueFarFromPark extends OpMode {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(132.5, 129.5, 180.0);
    private final Pose parkPose = poseFactory.of(129.5, 35.5, 180.0);

    private Path startToPark() {
        return line(startPose, parkPose).linear(startPose, parkPose);
    }

    private Command autoRoutine() {
        return sequential(
                follow(follower, startToPark())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }
}