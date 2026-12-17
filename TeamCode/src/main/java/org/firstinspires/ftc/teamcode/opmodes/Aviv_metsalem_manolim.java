package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.opmodes.autonomous.AutoActions;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Aviv-metsalem-manolim", group = "Autonomous")
public class Aviv_metsalem_manolim extends LinearOpMode {

    private Follower follower;
    private AutoActions actions; // created in runOpMode: hardwareMap is null in field initializers
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.5553, 8.9481, 0);
    private final Pose path1 = poseFactory.of(59.9657, 14.3331, 90);
    private final Pose point2Start = poseFactory.of(59.9657, 14.3331, 0);
    private final Pose point2 = poseFactory.of(60.0171, 0, 180);
    private final Pose point3Start = poseFactory.of(60.0171, 0, 0);
    private final Pose point3 = poseFactory.of(1.6249, 0, 90);
    private final Pose point4 = poseFactory.of(8.0177, 106.16, -93.4461);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                actions.shoot(),
                follow(follower, path2()),
                //intake
                follow(follower, path3()),
                //shoot
                follow(follower, path4())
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

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }
}
