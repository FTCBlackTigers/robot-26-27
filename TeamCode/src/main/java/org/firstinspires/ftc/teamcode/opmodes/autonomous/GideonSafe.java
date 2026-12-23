package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.commands.automations.AimAndShoot;
import org.firstinspires.ftc.teamcode.opmodes.AutonomousBase;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;

/**
 * Shoot the 4 balls it starts with, drive up the field and park in the loading zone. Red worked on 2026-12-23, except that
 * it stopped next to the zone; the last slide into it is new. {@link GideonSafeBlue} is the same auto for blue.
 */
@Autonomous(name = "Gideon SAFE RED (shoot + park)", group = "Autonomous")
public class GideonSafe extends AutonomousBase {
    private static final double SPEED = 0.5; // drove right at this speed

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final boolean blue;

    // Poses are the robot CENTER. The shooter fires out the back, so at the shoot pose the BACK points at the hive.
    private final Pose start, shootStart, besideHive, besideZone, park;

    public GideonSafe() {
        this(false);
    }

    protected GideonSafe(boolean blue) {
        this.blue = blue;
        start = pose(56, 9.2349, 180);
        shootStart = pose(56, 18, 267);
        // Same heading from the shot to the end: turning around on the way up lost up to 7 in of position on 2026-12-23
        besideHive = pose(27, 30, 267); // left of the hive frame (x 47) before driving up
        besideZone = pose(27, 108, 267);
        park = pose(11, 108, 267);      // the loading zone is x 0-11, y 96-119: about 8 in of the robot is inside
    }

    /**
     * Written for red. The field is not a mirror image: blue is red turned 180 degrees around the center (manual figure 9-2).
     * So blue starts at the FAR wall and shoots at the far blue basket, the one that is up when a match starts.
     */
    private Pose pose(double x, double y, double heading) {
        return blue ? poseFactory.of(144 - x, 144 - y, heading - 180) : poseFactory.of(x, y, heading);
    }

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    public void initialize() {
        Limelight.redAlliance = !blue; // gamepad1 X / B can still change it during INIT
        super.initialize();
    }

    @Override
    protected Command routine() {
        return new SequentialCommandGroup(
                driveInto(path1(), SPEED),
                new AimAndShoot(robot, () -> gamepad2.rumble(800)),
                driveInto(path2(), SPEED),
                driveInto(path3(), SPEED),
                driveInto(path4(), SPEED)
        );
    }

    public Path path1() {
        return Paths.line(start, shootStart).linear(start, shootStart);
    }

    public Path path2() {
        return Paths.line(shootStart, besideHive).linear(shootStart, besideHive);
    }

    public Path path3() {
        return Paths.line(besideHive, besideZone).linear(besideHive, besideZone);
    }

    public Path path4() {
        return Paths.line(besideZone, park).linear(besideZone, park);
    }
}
