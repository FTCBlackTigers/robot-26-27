package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.opmodes.autonomous.AutoActions;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "AutoPath 2", group = "Autonomous")
public class AutoPath2 extends LinearOpMode {

    private Follower follower;
    private AutoActions actions; // created in runOpMode: hardwareMap is null in field initializers

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55.445, 7.406, 90);
    private final Pose fff = poseFactory.of(55.4378, 21.4555, 90);
    private final Pose point2Start = poseFactory.of(55.4378, 21.4555, 90);
    private final Pose point2 = poseFactory.of(55.5636, 121.986, 90);
    private final Pose point3Start = poseFactory.of(55.5636, 121.986, 90);
    private final Pose point3 = poseFactory.of(47.1396, 130.4651, 90);
    private final Pose point4Start = poseFactory.of(47.1396, 130.4651, 90);
    private final Pose point4 = poseFactory.of(73.7562, 115.8647, 270);
    // The export had 90 here, but path 4 ends at 270: the robot would spin 180 at once when path 5 starts
    private final Pose point5Start = poseFactory.of(73.7562, 115.8647, 270);
    private final Pose point5 = poseFactory.of(118.304, 95.2821, 0);
    private final Pose point6Start = poseFactory.of(118.304, 95.2821, 0);
    private final Pose point6 = poseFactory.of(131.2028, 94.8996, 0);
    private final Pose point7Start = poseFactory.of(131.2028, 94.8996, 0);
    private final Pose point7 = poseFactory.of(58.7262, 131.2937, 270);

    // Autonomous routine
    public Command autoRoutine() {
        // Delete a shootAtStop line for any stop where the shooter doesn't face the goal
        return sequential(
                actions.spinUp(),
                follow(follower, fff()),
                actions.shootAtStop(follower),
                follow(follower, path2()),
                actions.shootAtStop(follower),
                follow(follower, path3()),
                actions.shootAtStop(follower),
                follow(follower, path4()),
                actions.shootAtStop(follower),
                follow(follower, path5()),
                actions.shootAtStop(follower),
                follow(follower, path6()),
                actions.shootAtStop(follower),
                follow(follower, path7()),
                actions.shootAtStop(follower)
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.createFollower(hardwareMap);
        actions = new AutoActions(hardwareMap, telemetry);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            actions.periodic();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        actions.stopAll();
    }

    public Path fff() {
        return Paths.line(start, fff).linear(start, fff);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }
}
