package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.commands.automations.AimAndShoot;
import org.firstinspires.ftc.teamcode.commands.drive.Shake;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeIn;
import org.firstinspires.ftc.teamcode.opmodes.MainTeleOpRed;

/**
 * {@link GideonSafe} for red from the normal spot, plus the flower on the far wall: shoot the preload, collect the flower's 4
 * balls, shoot them at the far red basket, park. {@link GideonSafeBlueFlower} is the same auto for blue.
 * <p>
 * The far basket is only up if the preload tipped the hive. The tags are on the underside of the baskets (manual figure 9-10), so from the
 * far side the far basket's tags face the robot only when it is up. So the second shot must see the OTHER basket's tags than the
 * preload shot did. Else it gives up and the robot parks with the balls still inside. Not by tag number: see getGoalFace().
 * <p>
 * Time is tight, so it checks the clock: too late after the preload = park without the flower; the second shot
 * is cut off when it is time to park.
 */
@Autonomous(name = "Gideon SAFE RED + FLOWER (shoot, flower, shoot, park)", group = "Autonomous", preselectTeleOp = MainTeleOpRed.NAME)
public class GideonSafeRedFlower extends GideonSafe {
    /** Preload shot over later than this = no time for the flower (about 12 s until the second shot, which needs 3-4 s). */
    public static double LAST_FLOWER_START_S = 11;
    /** The second shot stops here, so the park still fits. */
    public static double PARK_AT_S = 26.5;

    private static final double PICKUP_SPEED = 0.25; // into the flower
    private static final long COLLECT_MS = 400;      // standing still first
    private static final long SHAKE_MS = 2000;       // then small moves back and forward, so the balls come out (team, 2026-12-27)

    // In line with the flower, ~14 in between the lowered arm (reaches ~18 in from the center) and the flower (front at y 139)
    public static final double NEAR_FLOWER_Y = 107;

    // Turns around on the way up. At this speed that was right within ~1 in on 2026-12-23
    // The arm drops here, 18 in to the side of the flower. On 2026-12-27 it dropped right in front of it and got stuck on it
    private final Pose upField = pose(29, 105, 90);
    private final Pose nearFlower = pose(47.4, NEAR_FLOWER_Y, 90);
    private final Pose outOfFlower = pose(47.4, 112, 90); // the arm folds from here on
    private final Pose atFlower = pose(47.4, 131.5, 90); // with the arm down it is stopped before this, that's fine
    // The normal shooting spot seen from the other side (56, 14 -> y 130), 2 in less because the position is less exact here.
    // x 62 and not 56: beside the flower (x 44-51), so the front can't hit it
    private final Pose shootFlower = pose(62, 128, 87);

    private final ElapsedTime sinceStart = new ElapsedTime();
    private boolean gaveUp = false; // no preload shot: still full
    private boolean armDown = true;

    public GideonSafeRedFlower() {
        this(false);
    }

    /** Poses are written for red, {@link GideonSafe#pose} turns them around for blue. */
    protected GideonSafeRedFlower(boolean blue) {
        super(blue, false);
        park = Park.FAR; // the end next to the flower, saves over a second
    }

    @Override
    protected void chooseOptions() {
        super.chooseOptions();
        if (gamepad1.yWasPressed()) {
            armDown = !armDown;
            rebuildRoutine();
        }
        telemetry.addData("ARM at the flower (Y)", armDown ? "DOWN" : "FOLDED");
        telemetry.addLine("With more than ~2 s WAIT it probably skips the flower");
    }

    @Override
    protected Command routine() {
        return new SequentialCommandGroup(
                new InstantCommand(sinceStart::reset),
                shootPreload(() -> {
                    gaveUp = true;
                    gamepad2.rumble(800);
                }),
                new ConditionalCommand(flowerAndShot(), parkAfterPreload(),
                        () -> !gaveUp && park != Park.STAY && sinceStart.seconds() < LAST_FLOWER_START_S)
        );
    }

    private boolean seesOtherBasket() {
        int face = robot.limelight.getGoalFace();
        return face != -1 && face != preloadShot.getShotFace();
    }

    private Command flowerAndShot() {
        SequentialCommandGroup commands = new SequentialCommandGroup(
                driveInto(path3(), SPEED),
                driveInto(path6(), SPEED)
        );
        if (armDown) commands.addCommands(new InstantCommand(robot.flower::open)); // it swings down during path 7
        commands.addCommands(driveInto(path7(), SPEED));
        commands.addCommands(
                new SequentialCommandGroup(
                        driveInto(path8(), PICKUP_SPEED),
                        new WaitCommand(COLLECT_MS),
                        Shake.backAndForward(robot.drivetrain).withTimeout(SHAKE_MS),
                        driveInto(path9(), SPEED) // straight back, the arm is still in the flower
                ).deadlineWith(new IntakeIn(robot.intake)),
                new InstantCommand(robot.flower::close),
                driveSpinningUp(path10(), SPEED),
                new AimAndShoot(robot, () -> gamepad2.rumble(800), this::seesOtherBasket, () -> sinceStart.seconds() > PARK_AT_S),
                driveInto(path11(), SPEED),
                driveInto(path12(), SPEED)
        );
        return commands;
    }

    public Path path6() {
        return Paths.line(besideHive, upField).linear(besideHive, upField);
    }

    public Path path7() {
        return Paths.line(upField, nearFlower).linear(upField, nearFlower);
    }

    public Path path8() {
        return Paths.line(nearFlower, atFlower).linear(nearFlower, atFlower);
    }

    public Path path9() {
        return Paths.line(atFlower, outOfFlower).linear(atFlower, outOfFlower);
    }

    public Path path10() {
        return Paths.line(outOfFlower, shootFlower).linear(outOfFlower, shootFlower);
    }

    public Path path11() {
        Pose besideZone = pose(27, park.y, 90);
        return Paths.line(shootFlower, besideZone).linear(shootFlower, besideZone);
    }

    public Path path12() {
        Pose besideZone = pose(27, park.y, 90), parked = pose(11, park.y, 90);
        return Paths.line(besideZone, parked).linear(besideZone, parked);
    }
}
