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
 * The one to show and use in matches: shoot the 4 balls it starts with, then drive up the field and park. It touches nothing.
 * The garden and flower pickups are in {@link GideonPickupTest} until they work: 0 balls collected in the 2026-12-23 runs.
 */
@Autonomous(name = "Bestest Goodest Autonomus by the Gideon", group = "Autonomous")
public class GideonAuto extends AutonomousBase {
    private static final double SPEED = 0.5; // drove right at this speed

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses are the robot CENTER. The shooter fires out the back, so at the shoot pose the BACK points at the hive.
    private final Pose start = poseFactory.of(56, 9.2349, 180);
    private final Pose shootStart = poseFactory.of(56, 18, 267);
    // Same heading from the shot to the end: turning around on the way up lost up to 7 in of position on 2026-12-23
    private final Pose besideHive = poseFactory.of(27, 30, 267); // left of the hive frame (x 47) before driving up
    private final Pose park = poseFactory.of(27, 108, 267);      // in the open, next to the red loading zone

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
                driveInto(path1(), SPEED),
                new AimAndShoot(robot, () -> gamepad2.rumble(800)),
                driveInto(path2(), SPEED),
                driveInto(path3(), SPEED)
        );
    }

    public Path path1() {
        return Paths.line(start, shootStart).linear(start, shootStart);
    }

    public Path path2() {
        return Paths.line(shootStart, besideHive).linear(shootStart, besideHive);
    }

    public Path path3() {
        return Paths.line(besideHive, park).linear(besideHive, park);
    }
}
