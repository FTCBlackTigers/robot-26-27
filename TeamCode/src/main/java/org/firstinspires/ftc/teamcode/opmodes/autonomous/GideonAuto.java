package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.commands.automations.AimAndShoot;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeIn;
import org.firstinspires.ftc.teamcode.opmodes.AutonomousBase;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;

/**
 * Red side. Shoot the preload, collect the garden, shoot, collect at the top flower, shoot, drive to the loading zone.
 * From a visualizer export (2026-12-23), with every path starting at the heading the last one ended at.
 * <p>
 * Shots use the same {@link AimAndShoot} as operator X: turn to the goal with the camera, wait until aimed, still and at
 * speed, then feed. No goal in view = it gives up after 4 s without feeding, and the auto drives on.
 */
@Autonomous(name = "Bestest Goodest Autonomus by the Gideon", group = "Autonomous")
public class GideonAuto extends AutonomousBase {
    /**
     * Which side of the robot points at the hive for a shot. true = the back (opposite the intake): guessed from the newer
     * exports, which turn their back to the hive at 3 stops. If it stops with the wrong side to the hive, set false.
     */
    private static final boolean SHOOTS_OUT_THE_BACK = true;

    // Intake keeps running this long after the robot arrived
    private static final long GARDEN_COLLECT_MS = 500;
    private static final long FLOWER_COLLECT_MS = 1500;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses are the robot CENTER. The shooting spots are farther from the hive than in the export: closer than ~47 in
    // from the camera to the tags isn't in shootingCalc.TABLE, and from 44 in nothing went in.
    private final Pose start = poseFactory.of(56, 9.2349, 180);
    private final Pose shootStart = poseFactory.of(56, 18, shotHeading(267));
    private final Pose gardenEntry = poseFactory.of(32, 12, 180);
    // As close to the audience wall as the start: the garden balls lie against it (y 0-3, x 0-12). Facing 180 only, no turning here
    private final Pose gardenEnd = poseFactory.of(11, 9.2349, 180);
    // Bends path 4 between the flower on the red wall (x 0-5, y 48) and the hive frame (x 47)
    private final Pose aroundFlower = poseFactory.of(34, 50, 0);
    private final Pose upField = poseFactory.of(28.5376, 108.3464, 90);
    private final Pose shootTop = poseFactory.of(59.5893, 128, shotHeading(88));
    private final Pose nearFlower = poseFactory.of(46.4037, 123.2147, 90);
    private final Pose atFlower = poseFactory.of(47.0295, 126.0556, 90);
    private final Pose shootFlower = poseFactory.of(44, 123, shotHeading(109));
    private final Pose loadingZone = poseFactory.of(14, 119.3193, 0);

    /** @param backToHive the heading (degrees) with the robot's back to the hive */
    private static double shotHeading(double backToHive) {
        return SHOOTS_OUT_THE_BACK ? backToHive : backToHive - 180;
    }

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    public void initialize() {
        Limelight.redAlliance = true; // this auto is for the red side (gamepad1 X / B can still change it during INIT)
        super.initialize();
    }

    @Override
    protected Command routine() {
        return new SequentialCommandGroup(
                new FollowPathCommand(follower, path1()),
                aimAndShoot(), // preload

                new FollowPathCommand(follower, path2()),
                new SequentialCommandGroup(
                        new FollowPathCommand(follower, path3()),
                        new WaitCommand(GARDEN_COLLECT_MS)
                ).deadlineWith(new IntakeIn(robot.intake)),
                new FollowPathCommand(follower, path4()),
                new FollowPathCommand(follower, path5()),
                aimAndShoot(), // garden balls

                new FollowPathCommand(follower, path6()),
                new SequentialCommandGroup(
                        new FollowPathCommand(follower, path7()),
                        new WaitCommand(FLOWER_COLLECT_MS)
                ).deadlineWith(new IntakeIn(robot.intake)),
                new FollowPathCommand(follower, path8()),
                aimAndShoot(), // flower balls

                new FollowPathCommand(follower, path9())
        );
    }

    private Command aimAndShoot() {
        return new AimAndShoot(robot, () -> gamepad2.rumble(800));
    }

    public Path path1() {
        return Paths.line(start, shootStart).linear(start, shootStart);
    }

    public Path path2() {
        return Paths.line(shootStart, gardenEntry).linear(shootStart, gardenEntry);
    }

    public Path path3() {
        return Paths.line(gardenEntry, gardenEnd).linear(gardenEntry, gardenEnd);
    }

    public Path path4() {
        return Paths.curve(gardenEnd, aroundFlower, upField).linear(gardenEnd, upField);
    }

    public Path path5() {
        return Paths.line(upField, shootTop).linear(upField, shootTop);
    }

    public Path path6() {
        return Paths.line(shootTop, nearFlower).linear(shootTop, nearFlower);
    }

    public Path path7() {
        return Paths.line(nearFlower, atFlower).linear(nearFlower, atFlower);
    }

    public Path path8() {
        return Paths.line(atFlower, shootFlower).linear(atFlower, shootFlower);
    }

    public Path path9() {
        return Paths.line(shootFlower, loadingZone).linear(shootFlower, loadingZone);
    }
}
