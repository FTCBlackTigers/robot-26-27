package org.firstinspires.ftc.teamcode.commands.automations;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.drive.AimAtTarget;
import org.firstinspires.ftc.teamcode.commands.intake.FeedAtSpeed;

/**
 * The one-button shot (operator X).
 * <ol>
 *   <li>Turn to the goal and spin up the flywheel, both until the end.</li>
 *   <li>Wait until ready: aimed, standing still, flywheel at speed. Pause, then check again.</li>
 *   <li>Run the funnel to feed the balls, pausing while the flywheel is slow, then stop everything.</li>
 * </ol>
 * Never feeds when the goal isn't in view or the robot isn't pointing at it: {@code onGiveUp} runs instead.
 */
public class AimAndShoot extends ParallelDeadlineGroup {
    /** Waits for this aim; if it can't get there before the timeout, {@link Robot#isAimed()} is good enough. */
    public static double AIM_DEG = 2;
    public static long SETTLE_MS = 200;         // the pause: must still be ready after this, then it feeds
    public static long READY_TIMEOUT_MS = 4000; // not ready by then = feed only if roughly aimed and at speed, else give up
    public static long FEED_MS = 2500;          // how long the funnel runs, pauses for the flywheel not counted. Raise it if balls are left inside

    public AimAndShoot(Robot robot, Runnable onGiveUp) {
        super(
                // The first command decides when the shot is over, the other two run next to it
                new SequentialCommandGroup(waitUntilReady(robot), feedOrGiveUp(robot, onGiveUp)),
                new AimAtTarget(robot.drivetrain, robot.limelight),
                robot.shooterFromDistance()
        );
    }

    private static Command waitUntilReady(Robot robot) {
        return new SequentialCommandGroup(
                // Checked twice: while swinging past the goal it can look ready for an instant
                new WaitUntilCommand(() -> isReady(robot)),
                new WaitCommand(SETTLE_MS),
                new WaitUntilCommand(() -> isReady(robot))
        ).withTimeout(READY_TIMEOUT_MS);
    }

    private static Command feedOrGiveUp(Robot robot, Runnable onGiveUp) {
        return new ConditionalCommand(
                new FeedAtSpeed(robot.funnel, robot.intake, robot.shooter, FEED_MS),
                new InstantCommand(onGiveUp),
                () -> canFeed(robot));
    }

    private static boolean isReady(Robot robot) {
        return robot.isAimed()
                && Math.abs(robot.limelight.getAimTx()) < AIM_DEG
                && !robot.drivetrain.isMoving()
                && robot.shooter.atSpeed(Robot.READY_TOLERANCE_RPM);
    }

    private static boolean canFeed(Robot robot) {
        // With a dead encoder atSpeed() is never true: by the timeout it has spun up anyway, so shoot
        return robot.isAimed()
                && (robot.shooter.atSpeed(Robot.READY_TOLERANCE_RPM) || robot.shooter.isEncoderBroken());
    }
}
