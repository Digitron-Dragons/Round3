package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class autotest extends LinearOpMode {

    private Follower follower;

    private final Pose start = new Pose(27.3631, 25.1821, Math.toRadians(90));
    private final Pose path1End = new Pose(27.3631, 117.0744, Math.toRadians(90));

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();

        // Build and follow the path
        Path path = line(start, path1End).linear(start, path1End);
        follower.follow(path);

        while (opModeIsActive()) {
            follower.update();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));

            if (follower.currentPath() != null) {
                telemetry.addData("Distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path index", follower.pathIndex());
            }

            telemetry.update();

            // Stop when the path is finished
            if (!follower.isBusy()) {
                break;
            }
        }

        follower.stop();
        follower.update();
    }
}