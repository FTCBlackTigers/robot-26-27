package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.commands.automations.AimAndShoot;
import org.firstinspires.ftc.teamcode.opmodes.AutonomousBase;
import org.firstinspires.ftc.teamcode.opmodes.MainTeleOpRed;

/**
 * Shoot the 4 balls it starts with, drive up the field and park in the loading zone. Red worked on 2026-12-23, except that
 * it stopped next to the zone; the last slide into it is new. {@link GideonSafeBlue} is the same auto for blue.
 * {@link GideonSafeRed2} / {@link GideonSafeBlue2} start next to the garden, for when the partner needs the normal spot.
 * <p>
 * Agree with the alliance partner during INIT (gamepad1): dpad up / down = wait before moving, dpad left / right = where to
 * park. Both robots leaving the wall and parking is a ranking point (SWARM, 16 points), and the zone is only 23 in wide,
 * so with a partner that parks too, take different ends.
 */
@Autonomous(name = "Gideon SAFE RED (shoot + park)", group = "Autonomous", preselectTeleOp = MainTeleOpRed.NAME)
public class GideonSafe extends AutonomousBase {
    protected static final double SPEED = 0.5; // drove right at this speed
    private static final int MAX_WAIT_S = 8; // longer and the park may not finish within the 30 s

    /** Where in the loading zone (red: x 0-11, y 96-119) the robot's center ends up. Each one is partly inside: that counts. */
    public enum Park {
        // The ends: about 7 in of the robot's 18 is inside, which leaves 16 of the zone's 23 in for the partner
        NEAR("loading zone, end NEAR our start (partner takes the far end)", 94),
        FAR("loading zone, end FAR from our start (partner takes the near end)", 121),
        MIDDLE("MIDDLE of the loading zone: NO ROOM for a partner", 108),
        STAY("don't drive: stay where it shot (partner needs the way)", Double.NaN);

        final String text;
        final double y;

        Park(String text, double y) {
            this.text = text;
            this.y = y;
        }
    }

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final boolean blue;

    // Poses are the robot CENTER. The shooter fires out the back, so at the shoot pose the BACK points at the hive.
    private final Pose start, turnSpot, shootStart;
    protected final Pose besideHive;

    protected Park park = Park.NEAR; // the middle blocked the whole zone (2026-12-26)
    private int waitSeconds = 0;

    public GideonSafe() {
        this(false, false);
    }

    /** @param byGarden start 22 in closer to our own wall, next to the garden. Shoots at an angle. */
    protected GideonSafe(boolean blue, boolean byGarden) {
        this.blue = blue;
        start = pose(byGarden ? 34 : 56, 9.2349, 180);
        // Too close and the balls miss: by the garden all 4 did from (34, 22) (2026-12-26). So shoot from as far back as fits: about
        // 48 in from the basket here, 56 in by the garden. Turning needs more room to the wall than that, so turn first, then back up
        turnSpot = byGarden ? pose(30, 22, 233) : pose(56, 18, 266);
        shootStart = byGarden ? pose(26, 17, 233) : pose(56, 14, 266);
        // Same heading from here to the end: turning around on the way up lost up to 7 in of position on 2026-12-23
        besideHive = pose(27, 30, 267); // left of the hive frame (x 47) before driving up
    }

    /**
     * Written for red. The field is not a mirror image: blue is red turned 180 degrees around the center (manual figure 9-2).
     * So blue starts at the FAR wall and shoots at the far blue basket, the one that is up when a match starts.
     */
    protected Pose pose(double x, double y, double heading) {
        return blue ? poseFactory.of(144 - x, 144 - y, heading - 180) : poseFactory.of(x, y, heading);
    }

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected boolean isRed() {
        return !blue;
    }

    @Override
    protected void chooseOptions() {
        int oldWait = waitSeconds;
        Park oldPark = park;
        if (gamepad1.dpadUpWasPressed()) waitSeconds = Math.min(MAX_WAIT_S, waitSeconds + 1);
        if (gamepad1.dpadDownWasPressed()) waitSeconds = Math.max(0, waitSeconds - 1);
        int step = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        choosePark(Park.values()[Math.floorMod(park.ordinal() + step, Park.values().length)]);
        if (waitSeconds != oldWait || park != oldPark) rebuildRoutine();

        telemetry.addData("WAIT before moving (dpad up / down)", "%d s", waitSeconds);
        telemetry.addData("PARK (dpad left / right)", park.text);
    }

    public void choosePark(Park park) {
        this.park = park;
    }

    @Override
    protected Command routine() {
        return new SequentialCommandGroup(shootPreload(() -> gamepad2.rumble(800)), parkAfterPreload());
    }

    protected AimAndShoot preloadShot; // a new one every time the routine is built

    protected Command shootPreload(Runnable onGiveUp) {
        preloadShot = new AimAndShoot(robot, onGiveUp);
        return new SequentialCommandGroup(
                new WaitCommand(waitSeconds * 1000L),
                new SequentialCommandGroup(driveInto(path1(), SPEED), driveInto(path2(), SPEED)).deadlineWith(robot.shooterFromDistance()),
                preloadShot
        );
    }

    protected Command parkAfterPreload() {
        if (park == Park.STAY) return new WaitCommand(0);
        return new SequentialCommandGroup(
                driveInto(path3(), SPEED),
                driveInto(path4(), SPEED),
                driveInto(path5(), SPEED)
        );
    }

    public Path path1() {
        return Paths.line(start, turnSpot).linear(start, turnSpot);
    }

    public Path path2() {
        return Paths.line(turnSpot, shootStart).linear(turnSpot, shootStart);
    }

    public Path path3() {
        return Paths.line(shootStart, besideHive).linear(shootStart, besideHive);
    }

    public Path path4() {
        return Paths.line(besideHive, besideZone()).linear(besideHive, besideZone());
    }

    public Path path5() {
        Pose parked = pose(11, park.y, 267); // about 8 in of the robot is inside
        return Paths.line(besideZone(), parked).linear(besideZone(), parked);
    }

    private Pose besideZone() {
        return pose(27, park.y, 267);
    }
}
