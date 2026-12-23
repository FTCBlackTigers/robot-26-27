package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends AutonomousBase {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses are the robot CENTER, kept 14 in from the walls (2026-12-23) so it can turn without its corners hitting
    private final Pose start = poseFactory.of(59.5553, 8.9481, 0);
    private final Pose path1 = poseFactory.of(59.9657, 14.3331, 90);
    private final Pose point2Start = poseFactory.of(59.9657, 14.3331, 90);
    private final Pose point2 = poseFactory.of(60.0171, 14, 180);
    private final Pose point3Start = poseFactory.of(60.0171, 14, 180);
    // x was 14 until 2026-12-23: backing up path 4 passed the flower on the red wall (x 0-5, y 48) with 0.7 in to spare, and
    // the robot hit the wall and then the flower. Now ~10 in from it, and the 180 turn at point 3 has room too
    private final Pose point3 = poseFactory.of(24, 22, 90);
    private final Pose point4 = poseFactory.of(22, 106.16, -93.4461);

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Command routine() {
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, path1()),
                new TurnToCommand(follower, path1.heading()).withTimeout(1500),
                shoot(2500).deadlineWith(robot.shooterFromDistance()),
                new FollowPathCommand(follower, path2()),
                //intake
                new FollowPathCommand(follower, path3()),
                //shoot
                new FollowPathCommand(follower, path4())
        );
    }

    public Path path1() {
        // Leave the wall first, then turn (TurnToCommand in routine): turning on the way hit the wall with a corner
        return Paths.line(start, path1).constant(start);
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
