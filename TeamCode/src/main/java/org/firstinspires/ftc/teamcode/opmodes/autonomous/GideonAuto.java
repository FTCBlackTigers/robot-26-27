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
    /** Speed limit for this auto (0-1). 0.5 drove accurately but slowly on 2026-12-23. */
    private static final double SPEED = 0.7;
    private static final double PICKUP_SPEED = 0.25; // into the balls

    // Intake keeps running this long after the robot arrived
    private static final long GARDEN_COLLECT_MS = 700;
    private static final long FLOWER_COLLECT_MS = 1500;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses are the robot CENTER. The shooting spots are farther from the hive than in the export: closer than ~47 in
    // from the camera to the tags isn't in shootingCalc.TABLE, and from 44 in nothing went in.
    // The shooter fires out the back (opposite the intake), so at a shoot pose the BACK points at the hive.
    private final Pose start = poseFactory.of(56, 9.2349, 180);
    private final Pose shootStart = poseFactory.of(56, 18, 267);
    // The garden balls lie in a row against the audience wall (y 0-3, x 0-11). Driving along the wall only pushed them away
    // (2026-12-23): they were beside the roller. So face the wall and drive into the row; the one in the corner stays.
    private final Pose gardenFront = poseFactory.of(10, 20, 270);
    private final Pose garden = poseFactory.of(10, 8.5, 270);
    private final Pose gardenOut = poseFactory.of(26, 26, 270); // away from the red wall before turning around
    // Bends path 5 between the flower on the red wall (x 0-5, y 48) and the hive frame (x 47)
    private final Pose aroundFlower = poseFactory.of(32, 60, 0);
    private final Pose upField = poseFactory.of(28.5376, 108.3464, 90);
    private final Pose shootTop = poseFactory.of(59.5893, 128, 88);
    // The flower is at x 47.4. On 2026-12-23 the robot ended up ~4 in left of its target here (measured from video) and 5 in
    // short, so aim 1.5 in right and drive until it touches the flower
    private final Pose nearFlower = poseFactory.of(48.9, 120, 90);
    private final Pose atFlower = poseFactory.of(48.9, 131.5, 90);
    private final Pose shootFlower = poseFactory.of(44, 123, 109);
    private final Pose loadingZone = poseFactory.of(14, 119.3193, 0);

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
                new FollowPathCommand(follower, path1()).setGlobalMaxPower(SPEED),
                aimAndShoot(), // preload

                driveInto(path2(), SPEED), // may touch the red wall
                new SequentialCommandGroup(
                        driveInto(path3(), PICKUP_SPEED),
                        new WaitCommand(GARDEN_COLLECT_MS),
                        new FollowPathCommand(follower, path4()) // intake still on, for a ball that is only half in
                ).deadlineWith(new IntakeIn(robot.intake)),
                new FollowPathCommand(follower, path5()),
                new FollowPathCommand(follower, path6()),
                aimAndShoot(), // garden balls

                new FollowPathCommand(follower, path7()),
                // The flower servo stays closed: open, it lifts the roller away from the balls and its arm hits the flower first
                new SequentialCommandGroup(
                        driveInto(path8(), PICKUP_SPEED),
                        new WaitCommand(FLOWER_COLLECT_MS)
                ).deadlineWith(new IntakeIn(robot.intake)),
                new FollowPathCommand(follower, path9()),
                aimAndShoot(), // flower balls

                new FollowPathCommand(follower, path10())
        );
    }

    private Command aimAndShoot() {
        return new AimAndShoot(robot, () -> gamepad2.rumble(800));
    }

    public Path path1() {
        return Paths.line(start, shootStart).linear(start, shootStart);
    }

    public Path path2() {
        return Paths.line(shootStart, gardenFront).linear(shootStart, gardenFront);
    }

    public Path path3() {
        return Paths.line(gardenFront, garden).linear(gardenFront, garden);
    }

    public Path path4() {
        return Paths.line(garden, gardenOut).linear(garden, gardenOut);
    }

    public Path path5() {
        return Paths.curve(gardenOut, aroundFlower, upField).linear(gardenOut, upField);
    }

    public Path path6() {
        return Paths.line(upField, shootTop).linear(upField, shootTop);
    }

    public Path path7() {
        return Paths.line(shootTop, nearFlower).linear(shootTop, nearFlower);
    }

    public Path path8() {
        return Paths.line(nearFlower, atFlower).linear(nearFlower, atFlower);
    }

    public Path path9() {
        return Paths.line(atFlower, shootFlower).linear(atFlower, shootFlower);
    }

    public Path path10() {
        return Paths.line(shootFlower, loadingZone).linear(shootFlower, loadingZone);
    }
}
