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
 * Simple BIOBUZZ (2026-2027) autonomous: Red Alliance, starting far from the
 * Red Loading Zone (tile A5) near the Red Garden (tile A1), and driving to park.
 * <p>
 * Pedro Pathing coordinates (141.5 x 141.5 in field, origin at bottom-left tile A1):
 * - Red Loading Zone: tile A5 (x ≈ 0–24, y ≈ 94–118)
 * - Start: tile A1 against the left perimeter wall (adjust x/y for your robot size)
 */
@Autonomous(name = "Red Far From Park")
public class AutoRedFarFromPark extends OpMode {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(9.0, 12.0, 0.0);
    private final Pose parkPose = poseFactory.of(12.0, 106.0, 0.0);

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
        assert follower != null;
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