package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

/**
 * Visualizer export, driving only for now. To shoot or collect, add shoot(1000) or
 * .deadlineWith(new IntakeIn(robot.intake)) like the example in {@link AutonomousBase}.
 */
@Autonomous(name = "AutoPath 3", group = "Autonomous")
public class AutoPath3 extends AutonomousBase {
    /** Speed limit for the whole auto (0-1). Raise to 1 once it drives the right path. */
    private static final double FIRST_RUN_SPEED = 0.5;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Each path starts at the pose where the last one ended. The export had separate start poses with headings that
    // didn't match (point 5 start 207 after 270, point 7 end 107 then 108), which makes the robot turn suddenly
    // Poses are the robot CENTER, kept 14 in from the walls (2026-12-23) so it can turn without its corners hitting
    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose path1 = poseFactory.of(56, 16.9941, 270);
    private final Pose point2 = poseFactory.of(19.6533, 14, 180);
    private final Pose point3 = poseFactory.of(14, 14, 180);
    private final Pose point4 = poseFactory.of(43.4199, 123.4056, 270);
    private final Pose point5 = poseFactory.of(60.0437, 129.719, 90);
    private final Pose point6 = poseFactory.of(46.925, 130, 90);
    private final Pose point7 = poseFactory.of(46.9006, 117.1271, 108);
    private final Pose point8 = poseFactory.of(47.0191, 130, 90);
    private final Pose point9 = poseFactory.of(46.684, 117.0634, 108);
    private final Pose point10 = poseFactory.of(14, 116.1887, 108);

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Command routine() {
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, path1()).setGlobalMaxPower(FIRST_RUN_SPEED),
                new FollowPathCommand(follower, path2()),
                new FollowPathCommand(follower, path3()),
                new FollowPathCommand(follower, path4()),
                new FollowPathCommand(follower, path5()),
                new FollowPathCommand(follower, path6()),
                new FollowPathCommand(follower, path7()),
                new FollowPathCommand(follower, path8()),
                new FollowPathCommand(follower, path9()),
                new FollowPathCommand(follower, path10())
        );
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).linear(path1, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).linear(point2, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).linear(point3, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).linear(point4, point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).linear(point5, point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).linear(point6, point7);
    }

    public Path path8() {
        return Paths.line(point7, point8).linear(point7, point8);
    }

    public Path path9() {
        return Paths.line(point8, point9).linear(point8, point9);
    }

    public Path path10() {
        return Paths.line(point9, point10).linear(point9, point10);
    }
}
