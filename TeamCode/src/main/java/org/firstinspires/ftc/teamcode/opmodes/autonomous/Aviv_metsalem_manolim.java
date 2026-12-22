package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
            import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.opmodes.AutonomousBase;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Aviv Metsalem Manolim", group = "Autonomous")
public class Aviv_metsalem_manolim extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses are the robot CENTER, kept 14 in from the walls (2026-12-23) so it can turn without its corners hitting
    private final Pose start = poseFactory.of(59.5553, 8.9481, 270);
    private final Pose point1 = poseFactory.of(59.4981, 14, 270);
    private final Pose point2Start = poseFactory.of(59.4981, 14, 270);
    private final Pose point2 = poseFactory.of(20.1232, 14, 180);
    private final Pose point3Start = poseFactory.of(20.1232, 14, 180);
    private final Pose point3 = poseFactory.of(14, 14, 180);
    private final Pose point4Start = poseFactory.of(14, 14, 180);
    private final Pose point4 = poseFactory.of(57.8253, 130, 270);
    private final Pose point5Start = poseFactory.of(57.8253, 130, 270);
    private final Pose point5 = poseFactory.of(46.7079, 130, 90);
    private final Pose point6Start = poseFactory.of(46.7079, 130, 90);
    private final Pose point6 = poseFactory.of(58.5841, 130, 90);
    private final Pose point7Start = poseFactory.of(58.5841, 130, 90);
    private final Pose point7 = poseFactory.of(46.464, 126.1483, 90);
    private final Pose point8Start = poseFactory.of(46.464, 126.1483, 90);
    private final Pose point8 = poseFactory.of(46.808, 130, 90);
    private final Pose point9Start = poseFactory.of(46.808, 130, 90);
    private final Pose point9 = poseFactory.of(58.0942, 130, 90);
    private final Pose point10Start = poseFactory.of(58.0942, 130, 90);
    private final Pose point10 = poseFactory.of(14, 105.8515, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7()),
                follow(follower, path8()),
                follow(follower, path9()),
                follow(follower, path10())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(start);
        follower.update();

        AutonomousBase.showStart(telemetry, start);
        telemetry.update();
        waitForStart();
        follower.setPose(start); // again: the robot may have been moved after INIT
        schedule(autoRoutine());

        while (opModeIsActive()) {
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

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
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

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }
}