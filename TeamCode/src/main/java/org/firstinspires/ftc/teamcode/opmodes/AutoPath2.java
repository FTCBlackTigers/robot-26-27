package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

@Autonomous(name = "AutoPath 2", group = "Autonomous")
public class AutoPath2 extends AutonomousBase {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses are the robot CENTER, kept 14 in from the walls (2026-12-23) so it can turn without its corners hitting
    private final Pose start = poseFactory.of(55.445, 7.406, 90);
    private final Pose fff = poseFactory.of(55.4378, 21.4555, 90);
    private final Pose point2Start = poseFactory.of(55.4378, 21.4555, 90);
    private final Pose point2 = poseFactory.of(55.5636, 121.986, 90);
    private final Pose point3Start = poseFactory.of(55.5636, 121.986, 90);
    private final Pose point3 = poseFactory.of(47.1396, 130, 90);
    private final Pose point4Start = poseFactory.of(47.1396, 130, 90);
    private final Pose point4 = poseFactory.of(73.7562, 115.8647, 270);
    // The export had 90 here, but path 4 ends at 270: the robot would spin 180 at once when path 5 starts
    private final Pose point5Start = poseFactory.of(73.7562, 115.8647, 270);
    private final Pose point5 = poseFactory.of(118.304, 95.2821, 0);
    private final Pose point6Start = poseFactory.of(118.304, 95.2821, 0);
    private final Pose point6 = poseFactory.of(130, 94.8996, 0);
    private final Pose point7Start = poseFactory.of(130, 94.8996, 0);
    private final Pose point7 = poseFactory.of(58.7262, 130, 270);

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Command routine() {
        // Delete a shoot line for any stop where the shooter doesn't face the goal
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, fff()),
                shoot(1000),
                new FollowPathCommand(follower, path2()),
                shoot(1000),
                new FollowPathCommand(follower, path3()),
                shoot(1000),
                new FollowPathCommand(follower, path4()),
                shoot(1000),
                new FollowPathCommand(follower, path5()),
                shoot(1000),
                new FollowPathCommand(follower, path6()),
                shoot(1000),
                new FollowPathCommand(follower, path7()),
                shoot(1000)
        ).deadlineWith(robot.shooterFromDistance()); // flywheel on for the whole auto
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
