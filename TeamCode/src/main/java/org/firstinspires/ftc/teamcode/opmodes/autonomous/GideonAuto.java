package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.RobotLog;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.commands.automations.AimAndShoot;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeIn;
import org.firstinspires.ftc.teamcode.opmodes.AutonomousBase;
import org.firstinspires.ftc.teamcode.opmodes.MainTeleOpRed;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;

/**
 * Red side. Shoot the preload, collect the garden, collect at the top flower, shoot all of those, drive to the loading zone.
 * One shot for both pickups: a separate garden shot took ~5 s, and then the flower balls did not fit in the 30 s.
 * From a visualizer export (2026-12-23), with every path starting at the heading the last one ended at.
 * <p>
 * Shots use the same {@link AimAndShoot} as operator X: turn to the goal with the camera, wait until aimed, still and at
 * speed, then feed. No goal in view = it gives up after 4 s without feeding. If that
 * is the first shot, the auto stops there.
 */
@Autonomous(name = "Bestest Goodest Autonomus by the Gideon", group = "Autonomous", preselectTeleOp = MainTeleOpRed.NAME)
public class GideonAuto extends AutonomousBase {
    // Speed limits (0-1). On 2026-12-23 the long path up the field at 0.7, while turning around, lost ~7 in of position and the
    // robot drove into the flower. At 0.5 it was right within ~1 in, so only the first part is fast.
    private static final double SPEED = 0.7;
    private static final double LONG_SPEED = 0.5;
    private static final double PICKUP_SPEED = 0.25; // into the balls

    // Intake keeps running this long after the robot arrived
    private static final long GARDEN_COLLECT_MS = 600; // twice. The arm needs ~0.7 s to swing
    private static final long FLOWER_COLLECT_MS = 1500;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses are the robot CENTER. The shooting spots are farther from the hive than in the export: closer than ~47 in
    // from the camera to the tags isn't in shootingCalc.TABLE, and from 44 in nothing went in.
    // The shooter fires out the back (opposite the intake), so at a shoot pose the BACK points at the hive.
    private final Pose start = poseFactory.of(56, 9.2349, 180);
    private final Pose shootStart = poseFactory.of(56, 18, 267);
    // The garden balls lie in a row against the audience wall (y 0-3, x 0-11). Next to the red wall, to reach the most of them.
    // The intake alone only squeezed them against the wall (2026-12-23, 0 collected). The "flower" arm swings out ~10 in in front:
    // it touches the wall first and knocked a ball loose. So go in with the arm out, fold it, then go in again with the intake.
    private final Pose gardenFront = poseFactory.of(8.5, 22, 270); // room for the arm
    private final Pose garden = poseFactory.of(8.5, 8.5, 270);
    private final Pose gardenOut = poseFactory.of(26, 26, 270); // away from the red wall before turning around
    // Bends path 7 between the flower on the red wall (x 0-5, y 48) and the hive frame (x 47)
    private final Pose aroundFlower = poseFactory.of(32, 60, 0);
    private final Pose upField = poseFactory.of(28.5376, 108.3464, 90);
    private final Pose shootFlower = poseFactory.of(44, 123, 109);
    // The flower is at x 47.4. On 2026-12-23 the robot ended up ~4 in left of its target here (measured from video) and 5 in
    // short; aimed 1.5 in right after that, it ended up a few in too far right. So aim at the flower itself: the position is only good to a few in here
    private final Pose nearFlower = poseFactory.of(47.4, 120, 90);
    private final Pose atFlower = poseFactory.of(47.4, 131.5, 90);
    private final Pose loadingZone = poseFactory.of(14, 119.3193, 0);

    private boolean gaveUp = false; // a shot was skipped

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
        // driveInto everywhere: something in the way then costs one path, not the rest of the auto (WallGuard)
        return new SequentialCommandGroup(
                driveInto(path1(), SPEED),
                aimAndShoot(), // preload
                // No shot = robot placed wrong or no goal in view, and it is still full of balls. Driving on would be blind
                new ConditionalCommand(pickupsAndShot(), new InstantCommand(() -> RobotLog.addGlobalWarningMessage(
                        "Auto stopped: no first shot. Was the intake pointing at the RED wall? Check the camera too.")), () -> !gaveUp)
        );
    }

    private Command pickupsAndShot() {
        return new SequentialCommandGroup(
                armOut(),
                driveInto(path2(), SPEED),
                new SequentialCommandGroup(
                        driveInto(path3(), PICKUP_SPEED), // ends when the arm is against the wall
                        armIn(),
                        new WaitCommand(GARDEN_COLLECT_MS),
                        driveInto(path4(), LONG_SPEED),
                        driveInto(path5(), PICKUP_SPEED),
                        new WaitCommand(GARDEN_COLLECT_MS),
                        driveInto(path6(), LONG_SPEED) // intake still on, for a ball that is only half in
                ).deadlineWith(new IntakeIn(robot.intake)),
                driveInto(path7(), LONG_SPEED),
                driveInto(path8(), LONG_SPEED),

                new SequentialCommandGroup(
                        driveInto(path9(), PICKUP_SPEED),
                        new WaitCommand(FLOWER_COLLECT_MS)
                ).deadlineWith(new IntakeIn(robot.intake)),
                driveInto(path10(), LONG_SPEED),
                aimAndShoot(), // garden and flower balls

                driveInto(path11(), LONG_SPEED)
        );
    }

    /** The "flower" servo's arm: folded on top of the robot, or out in front of the intake. */
    private Command armOut() {
        return new InstantCommand(robot.flower::open);
    }

    private Command armIn() {
        return new InstantCommand(robot.flower::close);
    }

    private Command aimAndShoot() {
        return new AimAndShoot(robot, () -> {
            gaveUp = true;
            gamepad2.rumble(800);
        });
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
        return Paths.line(garden, gardenFront).linear(garden, gardenFront);
    }

    public Path path5() {
        return Paths.line(gardenFront, garden).linear(gardenFront, garden);
    }

    public Path path6() {
        return Paths.line(garden, gardenOut).linear(garden, gardenOut);
    }

    public Path path7() {
        return Paths.curve(gardenOut, aroundFlower, upField).linear(gardenOut, upField);
    }

    public Path path8() {
        return Paths.line(upField, nearFlower).linear(upField, nearFlower);
    }

    public Path path9() {
        return Paths.line(nearFlower, atFlower).linear(nearFlower, atFlower);
    }

    public Path path10() {
        return Paths.line(atFlower, shootFlower).linear(atFlower, shootFlower);
    }

    public Path path11() {
        return Paths.line(shootFlower, loadingZone).linear(shootFlower, loadingZone);
    }
}
