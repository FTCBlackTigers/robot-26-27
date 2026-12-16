package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends AutonomousBase {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.5553, 8.9481, 0);
    private final Pose path1 = poseFactory.of(59.9657, 14.3331, 90);
    private final Pose point2Start = poseFactory.of(59.9657, 14.3331, 0);
    private final Pose point2 = poseFactory.of(60.0171, 0, 180);
    private final Pose point3Start = poseFactory.of(60.0171, 0, 0);
    private final Pose point3 = poseFactory.of(1.6249, 0, 90);
    private final Pose point4 = poseFactory.of(8.0177, 106.16, -93.4461);

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Command routine() {
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, path1()),
                shoot(2500).deadlineWith(robot.shooterFromDistance()),
                new FollowPathCommand(follower, path2()),
                //intake
                new FollowPathCommand(follower, path3()),
                //shoot
                new FollowPathCommand(follower, path4())
        );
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
