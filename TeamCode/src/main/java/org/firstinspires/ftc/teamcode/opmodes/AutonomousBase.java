package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.intake.Funnel_In;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.util.Debounced;

/**
 * Base for autos that use the robot's SolversLib commands (the same ones as TeleOp). AutoPath2 is a full example.
 * <p>
 * From a Pedro visualizer export: copy its poses and path methods into a class like this, and write the routine with
 * FollowPathCommand instead of follow(). Don't copy its runOpMode(): this class creates the robot and runs the loop.
 * <pre>
 * &#64;Autonomous(name = "Red Goal", group = "Autonomous")
 * public class RedGoal extends AutonomousBase {
 *     // poses from the export
 *
 *     protected Pose startPose() { return start; }
 *
 *     protected Command routine() {
 *         return new SequentialCommandGroup(
 *                 new FollowPathCommand(follower, path1()),
 *                 shoot(1000),
 *                 new FollowPathCommand(follower, path2()).deadlineWith(new IntakeIn(robot.intake)), // collect while driving
 *                 new FollowPathCommand(follower, path3()),
 *                 shoot(1000)
 *         ).deadlineWith(robot.shooterFromDistance()); // flywheel on for the whole auto
 *     }
 *
 *     // path methods from the export
 * }
 * </pre>
 * The TeleOp commands (IntakeIn, Funnel_In, ShooterCommand, ...) run until stopped, so alone in a sequence they block
 * it forever. Give them an end: {@code .withTimeout(ms)}, or {@code something.deadlineWith(command)}.
 * A command object can be used only once: write {@code new ...} each time.
 * <p>
 * The routine is built during INIT and starts on START (the scheduler doesn't run during INIT).
 */
public abstract class AutonomousBase extends CommandOpMode {
    public static long READY_TIMEOUT_MS = 2000;         // shoot anyway if not ready by then
    public static double AT_SPEED_TOLERANCE_RPM = 150;
    public static long STILL_MS = 200;

    // Must be higher than WallGuard's STUCK_SPEED / STUCK_TURN_SPEED (2 in/s, 11 deg/s) and quicker than its 0.7 s. On 2026-12-23 this used
    // isMoving() (1 in/s): the robot wobbled against the flower a bit faster than that, so WallGuard stopped the auto first.
    public static double BLOCKED_SPEED = 3;       // inches/s
    public static double BLOCKED_TURN_SPEED = 15; // degrees/s

    protected Robot robot;
    protected Follower follower;

    /** Where the robot is placed on the field, in Pedro coordinates (inches, radians). */
    protected abstract Pose startPose();

    /** The whole autonomous as one command, usually a SequentialCommandGroup. */
    protected abstract Command routine();

    /**
     * Wait until the robot stands still and the flywheel is at speed (max {@link #READY_TIMEOUT_MS}), then run the
     * funnel for {@code feedMs}. The flywheel itself has to be on already: see deadlineWith in the example above.
     */
    protected Command shoot(long feedMs) {
        return new SequentialCommandGroup(
                new SequentialCommandGroup(
                        // An overshoot also has zero speed for an instant, when it turns back, so check again after a moment
                        new WaitUntilCommand(() -> !robot.drivetrain.isMoving()),
                        new WaitCommand(STILL_MS),
                        // With a dead encoder atSpeed() is never true, so don't wait for it
                        new WaitUntilCommand(() -> !robot.drivetrain.isMoving()
                                && (robot.shooter.atSpeed(AT_SPEED_TOLERANCE_RPM) || robot.shooter.isEncoderBroken()))
                ).withTimeout(READY_TIMEOUT_MS),
                new Funnel_In(robot.funnel).withTimeout(feedMs)
        );
    }

    /**
     * Drives a path that may end against something (balls on a wall, a flower): done when the path ends or the robot is
     * blocked, and then it holds where it is. A plain FollowPathCommand would keep pushing, and after 0.7 s WallGuard stops
     * the whole auto. That happened in the garden corner on 2026-12-23.
     */
    protected Command driveInto(Path path, double maxPower) {
        return new FollowPathCommand(follower, path, maxPower).raceWith(new SequentialCommandGroup(
                new WaitCommand(400), // time to get moving
                new WaitUntilCommand(new Debounced(this::isBlocked, 200))));
    }

    private boolean isBlocked() {
        return robot.drivetrain.getSpeed() < BLOCKED_SPEED && Math.abs(robot.drivetrain.getTurnSpeed()) < BLOCKED_TURN_SPEED;
    }

    @Override
    public void initialize() {
        robot = new Robot(hardwareMap, telemetry);
        follower = robot.drivetrain.getFollower();
        robot.drivetrain.setPose(startPose());
        schedule(routine());
    }

    /** Runs during INIT. Only picks the goal: the paths stay the same. */
    @Override
    public void initialize_loop() {
        Limelight.chooseAlliance(gamepad1, telemetry);
        showStart(telemetry, startPose());
        telemetry.update();
    }

    /** Runs once at START. Set again here: moving the robot after INIT changes the position the Pinpoint measured. */
    @Override
    public void preRun() {
        robot.drivetrain.setPose(startPose());
    }

    /** Tells the drive team how to place the robot. The autos start in different directions, and a wrong one drives into a wall. */
    public static void showStart(Telemetry telemetry, Pose start) {
        String[] walls = {"RIGHT (x = 144)", "TOP (y = 144)", "LEFT (x = 0)", "BOTTOM (y = 0)"};
        int wall = Math.floorMod((int) Math.round(Math.toDegrees(start.heading()) / 90), 4);
        telemetry.addLine("PLACE THE ROBOT: intake points to the " + walls[wall] + " wall of the Pedro map");
        telemetry.addData("Robot center", "x %.0f  y %.0f", start.x(), start.y());
    }

    @Override
    public void run() {
        // Runs the commands and every subsystem's periodic() (follower update, shooter speed control, telemetry)
        super.run();
        telemetry.update();
    }
}
