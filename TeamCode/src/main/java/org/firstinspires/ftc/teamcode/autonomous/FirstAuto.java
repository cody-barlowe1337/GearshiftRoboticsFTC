package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedropathing.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class FirstAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Default starting pose
    private final Pose start = poseFactory.of(56, 8, 0);

    // 2 feet = 24 inches forward along +X (keeping Y and heading the same) :)
    private final Pose forward2Ft = poseFactory.of(start.x() + 24, start.y(), start.heading());

    public Command follow(Follower follower, Path path) {
        return Command.build()
                .setStart(() -> follower.follow(path))
                .setDone(() -> !follower.isBusy());
    }

    public Command autoRoutine() {
        return sequential(
                follow(follower, forwardPath())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();

        if (isStopRequested()) return;

        schedule(autoRoutine());

        while (opModeIsActive() && !isStopRequested()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path forwardPath() {
        return Paths.line(start, forward2Ft).constant(forward2Ft);
    }
}
