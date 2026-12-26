package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.drive.UntilBlocked;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;

/**
 * Base for autos that use the robot's SolversLib commands (the same ones as TeleOp). GideonSafe is a short example, GideonAuto a full one.
 * <p>
 * From a Pedro visualizer export: copy its poses and path methods into a class like this, and write the routine with
 * {@link #driveInto} instead of follow(). Don't copy its runOpMode(): this class creates the robot and runs the loop.
 * <pre>
 * &#64;Autonomous(name = "Red Goal", group = "Autonomous")
 * public class RedGoal extends AutonomousBase {
 *     // poses from the export
 *
 *     protected boolean isRed() { return true; }
 *
 *     protected Pose startPose() { return start; }
 *
 *     protected Command routine() {
 *         return new SequentialCommandGroup(
 *                 driveSpinningUp(path1(), 0.5),
 *                 new AimAndShoot(robot, () -> gamepad2.rumble(800)),
 *                 driveInto(path2(), 0.5).deadlineWith(new IntakeIn(robot.intake)), // collect while driving
 *                 driveSpinningUp(path3(), 0.5),
 *                 new AimAndShoot(robot, () -> gamepad2.rumble(800))
 *         );
 *     }
 *
 *     // path methods from the export
 * }
 * </pre>
 * The TeleOp commands (IntakeIn, Funnel_In, ShooterCommand, ...) run until stopped, so alone in a sequence they block
 * it forever. Give them an end: {@code .withTimeout(ms)}, or {@code something.deadlineWith(command)}.
 * A command object can be used only once: write {@code new ...} each time.
 * <p>
 * The routine is built during INIT and scheduled at START. Not earlier: schedule() starts the first command at once, timers and all.
 */
public abstract class AutonomousBase extends CommandOpMode {
    // Must be higher than WallGuard's STUCK_SPEED / STUCK_TURN_SPEED (2 in/s, 11 deg/s) and quicker than its 0.7 s. Slower
    // than that but faster than isMoving() (1 in/s) would otherwise stop the whole auto.
    public static double BLOCKED_SPEED = 3;       // inches/s
    public static double BLOCKED_TURN_SPEED = 15; // degrees/s

    private static final long RELEASE_AFTER_MS = 500; // still holding: time to stop exactly at the end of the path

    protected Robot robot;
    protected Follower follower;
    private Command routine;

    /** Whose goal it shoots at. Fixed by the auto: no button changes it, so an accidental press can't. */
    protected abstract boolean isRed();

    /** Where the robot is placed on the field, in Pedro coordinates (inches, radians). */
    protected abstract Pose startPose();

    /** The whole autonomous as one command, usually a SequentialCommandGroup. */
    protected abstract Command routine();

    /**
     * After the last path Pedro keeps holding the robot there, so a partner that pushed it out of the way got pushed back
     * (2026-12-26). So let go at the end: the wheels only brake.
     */
    protected Command routineThenRelease() {
        return new SequentialCommandGroup(
                routine(),
                new WaitCommand(RELEASE_AFTER_MS),
                new InstantCommand(robot.drivetrain::stop, robot.drivetrain)
        );
    }

    /**
     * {@link #driveInto} with the flywheel already spinning up, for the path before a shot: the shot then doesn't start from a
     * standstill. Until the goal is in view it runs at the manual speed, which is about the same as the table's.
     */
    protected Command driveSpinningUp(Path path, double maxPower) {
        return driveInto(path, maxPower).deadlineWith(robot.shooterFromDistance());
    }

    /**
     * Drives a path that may end against something (balls on a wall, a flower): done when the path ends or the robot is
     * blocked, and then it holds where it is. A plain FollowPathCommand would keep pushing, and after 0.7 s WallGuard stops
     * the whole auto. That happened in the garden corner on 2026-12-23.
     */
    protected Command driveInto(Path path, double maxPower) {
        return new FollowPathCommand(follower, path, maxPower).raceWith(new UntilBlocked(this::isBlocked));
    }

    private boolean isBlocked() {
        return robot.drivetrain.getSpeed() < BLOCKED_SPEED && Math.abs(robot.drivetrain.getTurnSpeed()) < BLOCKED_TURN_SPEED;
    }

    @Override
    public void initialize() {
        Limelight.redAlliance = isRed();
        robot = new Robot(hardwareMap, telemetry);
        follower = robot.drivetrain.getFollower();
        robot.drivetrain.setPose(startPose());
        routine = routineThenRelease();
    }

    /** Runs during INIT. */
    @Override
    public void initialize_loop() {
        telemetry.addData("ALLIANCE", isRed() ? "RED" : "BLUE");
        chooseOptions();
        showStart(telemetry, startPose());
        telemetry.update();
    }

    /** Runs in every INIT loop: lets an auto offer choices on the gamepad. After a change call {@link #rebuildRoutine()}. */
    protected void chooseOptions() {
    }

    protected void rebuildRoutine() {
        routine = routineThenRelease();
    }

    /** Runs once at START. Set again here: moving the robot after INIT changes the position the Pinpoint measured. */
    @Override
    public void preRun() {
        robot.drivetrain.setPose(startPose());
        schedule(routine);
    }

    /** Tells the drive team how to place the robot. The autos start in different directions, and a wrong one drives into a wall. */
    public static void showStart(Telemetry telemetry, Pose start) {
        String[] walls = {"BLUE (x = 144)", "FAR (y = 144)", "RED (x = 0)", "AUDIENCE (y = 0)"};
        int wall = Math.floorMod((int) Math.round(Math.toDegrees(start.heading()) / 90), 4);
        telemetry.addLine("PLACE THE ROBOT: intake points to the " + walls[wall] + " wall");
        telemetry.addData("Robot center", "x %.0f  y %.0f", start.x(), start.y());
    }

    @Override
    public void run() {
        // Runs the commands and every subsystem's periodic() (follower update, shooter speed control, telemetry)
        super.run();
        telemetry.update();
    }
}
