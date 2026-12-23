package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.opmodes.AutonomousBase;

/**
 * Red side: garden, top flower, loading zone. From a visualizer export (2026-12-23), driving only for now. To shoot or
 * collect, add shoot(1000) or .deadlineWith(new IntakeIn(robot.intake)) like the example in {@link AutonomousBase}.
 * <p>
 * Same stops as the export, but its paths started at other headings than the previous one ended at (270 then 350, 40 then
 * 0, ...), so the robot spun around at almost every stop. Here every path starts exactly where the last one ended.
 */
@Autonomous(name = "Bestest Goodest Autonomus by the Gideon", group = "Autonomous")
public class GideonAuto extends AutonomousBase {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses are the robot CENTER, kept 14 in from the walls so it can turn without its corners hitting
    private final Pose start = poseFactory.of(56, 9.2349, 180);
    private final Pose offWall = poseFactory.of(56, 21.7393, 180);
    private final Pose garden = poseFactory.of(14, 14, 180);
    // Bends path 3 between the flower on the red wall (x 0-5, y 48) and the hive frame (x 47)
    private final Pose aroundFlower = poseFactory.of(34, 50, 0);
    private final Pose upField = poseFactory.of(28.5376, 108.3464, 90);
    private final Pose rightOfFlower = poseFactory.of(59.5893, 121.2135, 90);
    private final Pose nearFlower = poseFactory.of(46.4037, 123.2147, 90);
    private final Pose atFlower = poseFactory.of(47.0295, 126.0556, 90);
    private final Pose backOff = poseFactory.of(47.2353, 118.3987, 90);
    private final Pose loadingZone = poseFactory.of(14, 119.3193, 0); // back toward the red wall, like the export

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Command routine() {
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, path1()),
                new FollowPathCommand(follower, path2()),
                new FollowPathCommand(follower, path3()),
                new FollowPathCommand(follower, path4()),
                new FollowPathCommand(follower, path5()),
                new FollowPathCommand(follower, path6()),
                new FollowPathCommand(follower, path7()),
                new FollowPathCommand(follower, path8())
        );
    }

    public Path path1() {
        return Paths.line(start, offWall).linear(start, offWall);
    }

    public Path path2() {
        return Paths.line(offWall, garden).linear(offWall, garden);
    }

    public Path path3() {
        return Paths.curve(garden, aroundFlower, upField).linear(garden, upField);
    }

    public Path path4() {
        return Paths.line(upField, rightOfFlower).linear(upField, rightOfFlower);
    }

    public Path path5() {
        return Paths.line(rightOfFlower, nearFlower).linear(rightOfFlower, nearFlower);
    }

    public Path path6() {
        return Paths.line(nearFlower, atFlower).linear(nearFlower, atFlower);
    }

    public Path path7() {
        return Paths.line(atFlower, backOff).linear(atFlower, backOff);
    }

    public Path path8() {
        return Paths.line(backOff, loadingZone).linear(backOff, loadingZone);
    }
}
