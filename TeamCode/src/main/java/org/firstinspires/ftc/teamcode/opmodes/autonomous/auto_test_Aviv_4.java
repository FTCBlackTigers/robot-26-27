package org.firstinspires.ftc.teamcode.opmodes.autonomous;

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

import com.qualcomm.hardware.ams.AMSColorSensor;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.commands.shooter.ShooterCommand;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Autonomous(name = "auto_test_Aviv_4", group = "Autonomous")
public class auto_test_Aviv_4 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose path1 = poseFactory.of(56.2058, 15.7707, 270);
    private final Pose point2Start = poseFactory.of(56.2058, 15.7707, 270);
    private final Pose point2 = poseFactory.of(15.6821, 9.134, 180);
    private final Pose point3Start = poseFactory.of(15.6821, 9.134, 180);
    private final Pose point3 = poseFactory.of(10.3132, 9.2586, 180);
    private final Pose penStrokeStart = poseFactory.of(10.3132, 9.2586, 180);
    private final Pose penStroke = poseFactory.of(57.5776, 122.1531, 90);
    private final Pose penStrokeThrough1 = poseFactory.of(11.7129, 24.951, 0);
    private final Pose penStrokeThrough2 = poseFactory.of(16.363, 40.7018, 0);
    private final Pose penStrokeThrough3 = poseFactory.of(21.0106, 56.7715, 0);
    private final Pose penStrokeThrough4 = poseFactory.of(26.3406, 72.6927, 0);
    private final Pose penStrokeThrough5 = poseFactory.of(30.2038, 88.8253, 0);
    private final Pose penStrokeThrough6 = poseFactory.of(34.1144, 104.8886, 0);
    private final Pose penStrokeThrough7 = poseFactory.of(42.7386, 119.0457, 0);
    private final Pose point5 = poseFactory.of(9.1853, 115.7332, 7.5569);

    // Autonomous routine
    public Command autoRoutine() throws InterruptedException {
        return sequential(
                follow(follower, path1()),
                //shooter
                follow(follower, path2()),
                //intake
                follow(follower, path3()),
                //intake
                follow(follower, penStroke()),
                //shooter
                follow(follower, path5())
        );
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Scheduler.reset();
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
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
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path penStroke() {
        return Paths.through(penStrokeStart, penStrokeThrough1, penStrokeThrough2, penStrokeThrough3, penStrokeThrough4, penStrokeThrough5, penStrokeThrough6, penStrokeThrough7, penStroke).linear(penStrokeStart, penStroke);
    }

    public Path path5() {
        return Paths.line(penStroke, point5).reverseTangent();
    }
}
