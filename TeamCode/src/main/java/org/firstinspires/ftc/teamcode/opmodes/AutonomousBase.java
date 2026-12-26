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
import org.firstinspires.ftc.teamcode.commands.drive.UntilBlocked;
import org.firstinspires.ftc.teamcode.commands.intake.Funnel_In;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;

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
 * The routine is built during INIT and scheduled at START. Not earlier: schedule() starts the first command at once, timers and all.
 */
public abstract class AutonomousBase extends CommandOpMode {
    public static long READY_TIMEOUT_MS = 2000;         // shoot anyway if not ready by then
    public static double AT_SPEED_TOLERANCE_RPM = 150;
    public static long STILL_MS = 200;

    // Must be higher than WallGuard's STUCK_SPEED / STUCK_TURN_SPEED (2 in/s, 11 deg/s) and quicker than its 0.7 s. Slower
    // than that but faster than isMoving() (1 in/s) would otherwise stop the whole auto.
    public static double BLOCKED_SPEED = 3;       // inches/s
    public static double BLOCKED_TURN_SPEED = 15; // degrees/s

    protected Robot robot;
    protected Follower follower;
    private Command routine;

    /** After this long TeleOp no longer trusts the auto's heading: someone probably moved the robot. */
    private static final double HEADING_VALID_SECONDS = 60;
    private static double lastHeading = Double.NaN; // radians, survives until the next OpMode
    private static long lastHeadingNanos;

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
        return new FollowPathCommand(follower, path, maxPower).raceWith(new UntilBlocked(this::isBlocked));
    }

    private boolean isBlocked() {
        return robot.drivetrain.getSpeed() < BLOCKED_SPEED && Math.abs(robot.drivetrain.getTurnSpeed()) < BLOCKED_TURN_SPEED;
    }

    @Override
    public void initialize() {
        robot = new Robot(hardwareMap, telemetry);
        follower = robot.drivetrain.getFollower();
        robot.drivetrain.setPose(startPose());
        routine = routine();
    }

    /** Runs during INIT. Only picks the goal: the paths stay the same. */
    @Override
    public void initialize_loop() {
        Limelight.chooseAlliance(gamepad1, telemetry);
        chooseOptions();
        showStart(telemetry, startPose());
        telemetry.update();
    }

    /** Runs in every INIT loop: lets an auto offer choices on the gamepad. After a change call {@link #rebuildRoutine()}. */
    protected void chooseOptions() {
    }

    protected void rebuildRoutine() {
        routine = routine();
    }

    /**
     * The heading the last auto ended with, in radians on the field, for TeleOp's field-centric driving. NaN when no auto ran
     * just before. Only autos that extend this class report it.
     */
    public static double headingAfterAuto() {
        return (System.nanoTime() - lastHeadingNanos) / 1e9 < HEADING_VALID_SECONDS ? lastHeading : Double.NaN;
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
        lastHeading = follower.pose().heading();
        lastHeadingNanos = System.nanoTime();
        telemetry.update();
    }
}
