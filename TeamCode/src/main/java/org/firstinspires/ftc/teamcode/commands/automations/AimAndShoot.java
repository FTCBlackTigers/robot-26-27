package org.firstinspires.ftc.teamcode.commands.automations;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.drive.AimAtTarget;
import org.firstinspires.ftc.teamcode.commands.intake.FeedAtSpeed;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

import java.util.Locale;
import java.util.function.BooleanSupplier;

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
    public static double AIM_DEG = 3; // 2 until 2026-12-28 (team: more tolerance). About 3 in sideways at 56 in. Balls miss sideways: back to 2
    public static long SETTLE_MS = 200;         // must be ready this long without a break, then it feeds
    public static long AUTO_SETTLE_MS = 300;    // longer in autos: the first two balls missed and the next two went in (2026-12-27)
    public static long READY_TIMEOUT_MS = 4000; // not ready by then = feed only if roughly aimed and at speed, else give up
    public static long FEED_MS = 3500;          // how long the funnel runs, pauses for the flywheel not counted. Raise it if balls are left inside
    public static long AUTO_FEED_MS = 4500;     // longer in autos: every ball should be out before driving off

    public static double CANCEL_STICK = 0.3;    // driver's turn stick farther than this = cancel

    private final Robot robot;
    private final FeedAtSpeed feed;
    private final ElapsedTime total = new ElapsedTime();
    private BooleanSupplier rightGoal = () -> true;
    private BooleanSupplier cancelWhen = () -> false;
    private Runnable onCancel = () -> { };
    private boolean cancelled;
    private int goalFace = -1;
    private int balls;
    private String eachBall;
    private String firstBall; // what the shot looked like when feeding started

    /** For autos: nothing else drives the robot. */
    public AimAndShoot(Robot robot, Runnable onGiveUp) {
        this(robot, onGiveUp, new AimAtTarget(robot.drivetrain, robot.limelight),
                new FeedAtSpeed(robot.funnel, robot.shooter, AUTO_FEED_MS), AUTO_SETTLE_MS);
    }

    /**
     * For autos: also stops, with everything off, as soon as {@code stopWhen} is true (e.g. the time to park has come).
     * @param rightGoal while false nothing is fed: it gives up at the timeout and keeps the balls
     */
    public AimAndShoot(Robot robot, Runnable onGiveUp, BooleanSupplier rightGoal, BooleanSupplier stopWhen) {
        this(robot, onGiveUp);
        this.rightGoal = rightGoal;
        cancelWhen = stopWhen;
    }

    /**
     * For TeleOp: the driver's left stick keeps driving while the robot aims, and nothing is fed until it stands still and
     * aimed again. The turn stick ends the shot at once ({@code onCancel}), because the robot can't turn two ways.
     */
    public static Command forTeleOp(Robot robot, GamepadEx driver, Runnable onGiveUp, Runnable onCancel) {
        DriverGate gate = new DriverGate(
                () -> Math.hypot(driver.getLeftX(), driver.getLeftY()) >= Drivetrain.STICK_DEADBAND,
                () -> robot.isAimed() && !robot.drivetrain.isMoving());
        AimAndShoot shot = new AimAndShoot(robot, onGiveUp, new AimAtTarget(robot.drivetrain, robot.limelight, driver),
                new FeedAtSpeed(robot.funnel, robot.shooter, FEED_MS, gate), SETTLE_MS);
        // Not raceWith / interruptOn: SolversLib 0.3.6 doesn't call end() on the command that finished by itself in a race, so
        // after a normal shot the flywheel and the aiming would stay on forever
        shot.cancelWhen = () -> Math.abs(driver.getRightX()) > CANCEL_STICK;
        shot.onCancel = onCancel;
        return shot;
    }

    private AimAndShoot(Robot robot, Runnable onGiveUp, AimAtTarget aim, FeedAtSpeed feed, long settleMs) {
        // Not in super(...): the steps need rightGoal, which doesn't exist yet there
        super(new WaitCommand(0));
        this.robot = robot;
        this.feed = feed;
        // This one decides when the shot is over, the other two run next to it
        setDeadline(new SequentialCommandGroup(waitUntilReady(settleMs), feedOrGiveUp(onGiveUp)));
        addCommands(aim, robot.shooterFromDistance());
    }

    /** The basket ({@link org.firstinspires.ftc.teamcode.subsystems.Limelight#getGoalFace}) it shot at, -1 when nothing was fed. */
    public int getShotFace() {
        return goalFace;
    }

    @Override
    public void initialize() {
        cancelled = false;
        firstBall = null;
        goalFace = -1;
        balls = 0;
        eachBall = "";
        total.reset();
        feed.clearTimes();
        super.initialize();
    }

    @Override
    public void execute() {
        super.execute();
        recordBalls();
        if (firstBall == null && feed.getFedMs() > 0) {
            firstBall = String.format(Locale.US, "%.1f in, aim %.1f deg, %.0f of %.0f RPM, %.1f V",
                    robot.limelight.getDistanceFromTarget(), robot.limelight.getAimTx(), robot.shooter.getRpm(),
                    robot.shooter.getTargetRpm(), robot.shooter.getVoltage());
            goalFace = robot.limelight.getGoalFace();
        }
    }

    /** For finding out why a ball missed: when it left, the speed it was pushed at and the aim. */
    private void recordBalls() {
        if (feed.getBalls() == balls) return;
        balls = feed.getBalls();
        eachBall += String.format(Locale.US, " | #%d at %.1f s, %.0f RPM, %.1f deg", balls, feed.getLastBallMs() / 1000, feed.getPushRpm(), robot.limelight.getAimTx());
    }

    @Override
    public boolean isFinished() {
        // Finished goes first: cancelling a shot that ended in this same loop crashed the TeleOp (2026-12-26), because SolversLib's
        // SequentialCommandGroup.end(true) then looks for the step after the last one
        if (super.isFinished()) return true;
        if (cancelWhen.getAsBoolean()) {
            cancelled = true;
            onCancel.run();
        }
        return cancelled;
    }

    @Override
    public void end(boolean interrupted) {
        interrupted |= cancelled; // else the funnel would keep running: a group only stops its current step when interrupted
        super.end(interrupted);
        double feeding = feed.getFedMs() / 1000, flywheel = feed.getWaitedMs() / 1000;
        String times = String.format(Locale.US, "%.1f s%s: feeding %.1f (last ball at %.1f), waiting for flywheel %.1f, aiming + spin-up + driving %.1f",
                total.seconds(), interrupted ? " (cancelled)" : "", feeding, feed.getLastBallMs() / 1000, flywheel, total.seconds() - feeding - flywheel);
        times = (firstBall == null ? "nothing fed" : firstBall) + "; " + times + eachBall;
        robot.shooter.setLastShot(times);
        RobotLog.ii("AimAndShoot", times);
    }

    /** Closed from the moment the driver drives until the robot is still and aimed again. Open if they never drive. */
    static class DriverGate implements BooleanSupplier {
        private final BooleanSupplier driving, settled;
        private boolean open = true;

        DriverGate(BooleanSupplier driving, BooleanSupplier settled) {
            this.driving = driving;
            this.settled = settled;
        }

        @Override
        public boolean getAsBoolean() {
            if (driving.getAsBoolean()) open = false;
            else if (!open) open = settled.getAsBoolean();
            return open;
        }
    }

    private Command waitUntilReady(long settleMs) {
        // Ready without a break: while swinging past the goal, or while the flywheel speed swings, it can look ready for an instant
        ElapsedTime ready = new ElapsedTime();
        return new SequentialCommandGroup(
                new InstantCommand(ready::reset), // autos are built during INIT: the timer must not count from there
                new WaitUntilCommand(() -> {
                    if (!isReady()) ready.reset();
                    return ready.milliseconds() >= settleMs;
                })
        ).withTimeout(READY_TIMEOUT_MS);
    }

    private Command feedOrGiveUp(Runnable onGiveUp) {
        return new ConditionalCommand(
                feed,
                new InstantCommand(onGiveUp),
                this::canFeed);
    }

    private boolean isReady() {
        return robot.isAimed() && rightGoal.getAsBoolean()
                && Math.abs(robot.limelight.getAimTx()) < AIM_DEG
                && !robot.drivetrain.isMoving()
                && robot.shooter.atSpeed(Robot.READY_TOLERANCE_RPM);
    }

    private boolean canFeed() {
        // With a dead encoder atSpeed() is never true: by the timeout it has spun up anyway, so shoot
        return robot.isAimed() && rightGoal.getAsBoolean()
                && (robot.shooter.atSpeed(Robot.READY_TOLERANCE_RPM) || robot.shooter.isEncoderBroken());
    }
}
