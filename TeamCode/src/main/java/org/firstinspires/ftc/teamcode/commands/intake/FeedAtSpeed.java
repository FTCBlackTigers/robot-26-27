package org.firstinspires.ftc.teamcode.commands.intake;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Funnel;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.function.BooleanSupplier;

/**
 * Feeds the balls to the shooter, but pauses the funnel until the flywheel is at speed. Every ball slows the flywheel. With the
 * funnel always on, 4 balls left within half a second on 2026-12-23: some hit the rim or fell short (battery was low too).
 * That alone still let balls out in pairs, the second one slow (2026-12-27: 2 bursts of 2, 2 of 4 missed), because the flywheel only slows
 * when the next ball is already going in. So the funnel runs in short pushes with a rest after each, meant to be about one ball per push.
 * Finishes by itself after {@code feedMs} of feeding, pauses not counted, or {@link #MAX_EXTRA_MS} later than that in total.
 * Only the funnel: the intake stays off during a shot (team decision 2026-12-26). The driver can still hold LB to add it.
 */
public class FeedAtSpeed extends CommandBase {
    // 2026-12-23: with one limit of 100 the first ball went in and the next two, fed up to 100 RPM slow, fell short
    public static double PAUSE_DROP_RPM = 90;  // a ball slowed the flywheel by this much = pause
    public static double RESUME_DROP_RPM = 50; // back to this close = next ball (the encoder reads in steps of ~43 RPM). Never loosen it (Kobi 2026-12-28): slow balls fall short
    public static double RESUME_OVER_RPM = 80; // same, above the target: right after a ball the flywheel can overshoot, and the next one flies too far
    public static double MAX_PAUSE_MS = 2000;  // never gets back to speed (weak battery, stuck ball) = feed one ball anyway
    public static double MAX_EXTRA_MS = 3500;  // most time all pauses together may add
    // Full power: at 0.6 one ball went in, but with 4 loaded none came out (2026-12-23). Two balls can leave 0.1 s apart now
    public static double FUNNEL_POWER = 1.0;

    // Guesses from a video where two balls left 0.15 s apart; not yet run on the robot. Still two balls at once: lower PUSH_MS.
    // Too slow between balls: raise it, or lower REST_MS (0 = no pushes, funnel stays on)
    public static double PUSH_MS = 60;      // 100 still gave 2 bursts of 2 (2026-12-27)
    // Only until the first ball is out: starting at PUSH_MS took 1.7 s of tiny pushes (2026-12-27). It still stops as soon as a ball
    // slows the flywheel. Not yet run on the robot. The first two balls leave together: lower it (PUSH_MS = as before)
    public static double FIRST_PUSH_MS = 250;
    public static double REST_MS = 150;     // time for the ball to reach the flywheel and show as a drop in its speed
    public static double LONGER_MS = 30;    // no ball came out: the next push is this much longer, so it can't stay stuck
    public static double MAX_PUSH_MS = 300;
    /** Done early when at least one ball came out and then none for this long (waiting for the flywheel not counted): it's empty. */
    public static double EMPTY_MS = 1200;
    /** The robot holds 4, so after counting 4 it's done at once. Two balls together count as one: then {@link #EMPTY_MS} ends it. */
    public static int FULL_LOAD = 4;

    private final Funnel funnel;
    private final Shooter shooter;
    private final double feedMs;
    private final BooleanSupplier mayFeed;
    private final ElapsedTime total = new ElapsedTime();
    private final ElapsedTime loop = new ElapsedTime();
    private double fedMs, pausedMs, waitedMs, lastBallMs;
    private double pauseAtDrop = PAUSE_DROP_RPM;
    private boolean feeding;
    private double pushMs, restMs, pushLimitMs;
    private double pushRpm;
    private int balls;
    private boolean ballOut; // since the last push started
    private boolean slowPush; // gave up waiting for the speed: push until that one ball is out

    public FeedAtSpeed(Funnel funnel, Shooter shooter, long feedMs) {
        this(funnel, shooter, feedMs, () -> true);
    }

    /** @param mayFeed while false nothing is fed, whatever the flywheel does (e.g. the driver is driving) */
    public FeedAtSpeed(Funnel funnel, Shooter shooter, long feedMs, BooleanSupplier mayFeed) {
        this.mayFeed = mayFeed;
        this.funnel = funnel;
        this.shooter = shooter;
        this.feedMs = feedMs;
        // Not the shooter: ShooterCommand is running it.
        addRequirements(funnel);
    }

    /** Milliseconds of feeding in the last shot, with the rests between pushes but without waiting for the flywheel. */
    public double getFedMs() {
        return fedMs;
    }

    /** Milliseconds the last shot spent waiting for the flywheel. */
    public double getWaitedMs() {
        return waitedMs;
    }

    /**
     * How long the funnel had run when the last ball slowed the flywheel. Feeding longer than this did nothing, so it shows how
     * far {@code AimAndShoot.FEED_MS} can go down. 0 = no ball slowed it by {@link #PAUSE_DROP_RPM}.
     */
    public double getLastBallMs() {
        return lastBallMs;
    }

    /** How many times a ball slowed the flywheel in the last shot. Two balls close together count as one. */
    public int getBalls() {
        return balls;
    }

    /** Flywheel speed when the last push started. */
    public double getPushRpm() {
        return pushRpm;
    }

    public void clearTimes() {
        balls = 0;
        lastBallMs = 0;
        fedMs = 0;
        pausedMs = 0;
        waitedMs = 0;
    }

    @Override
    public void initialize() {
        clearTimes();
        feeding = false; // the first ball waits for the exact speed too
        pushMs = 0;
        restMs = REST_MS;
        pushLimitMs = FIRST_PUSH_MS;
        ballOut = false;
        slowPush = false;
        total.reset();
        loop.reset();
    }

    @Override
    public void execute() {
        double dt = loop.milliseconds();
        loop.reset();
        if (!mayFeed.getAsBoolean()) {
            feeding = false;
            restMs = REST_MS;
            funnel.stop();
            return;
        }
        // With a dead encoder the speed reads 0, so there is nothing to wait for
        double drop = shooter.getTargetRpm() - shooter.getRpm();
        // Also during the rest: a ball pushed at the end of a push only slows the flywheel after it
        if (!ballOut && fedMs > 0 && !shooter.isEncoderBroken() && drop >= pauseAtDrop) {
            ballOut = true;
            balls++;
            lastBallMs = fedMs;
        }
        if (feeding) pushMs += dt; else restMs += dt;
        boolean pushOver = REST_MS > 0 && !slowPush && pushMs >= pushLimitMs;
        if (feeding && (pushOver || !shouldFeed(true, drop, shooter.isEncoderBroken(), pausedMs, pauseAtDrop))) {
            feeding = false;
            restMs = 0;
        }
        boolean resting = !feeding && restMs < REST_MS;
        if (!feeding && !resting && shouldFeed(false, drop, shooter.isEncoderBroken(), pausedMs, pauseAtDrop)) {
            // Before 2026-12-26 every ball after the first give-up went without waiting: random weak shots, mostly on a low battery
            slowPush = pausedMs > MAX_PAUSE_MS;
            pauseAtDrop = pauseAtDrop(drop, pausedMs);
            if (fedMs > 0) pushLimitMs = ballOut ? PUSH_MS : Math.min(MAX_PUSH_MS, pushLimitMs + LONGER_MS);
            pushMs = 0;
            pushRpm = shooter.getRpm();
            ballOut = false;
            feeding = true;
        }
        if (feeding) {
            funnel.transfer(FUNNEL_POWER);
            pausedMs = 0; // the next ball waits again
        } else {
            funnel.stop();
        }
        if (feeding || resting) {
            fedMs += dt;
        } else {
            pausedMs += dt;
            waitedMs += dt;
        }
    }

    static boolean shouldFeed(boolean feeding, double dropRpm, boolean encoderBroken, double pausedMs, double pauseAtDrop) {
        if (encoderBroken || pausedMs > MAX_PAUSE_MS) return true;
        return feeding ? dropRpm < pauseAtDrop : dropRpm < RESUME_DROP_RPM && dropRpm > -RESUME_OVER_RPM;
    }

    /** How far below the target the next ball counts as gone. After giving up it starts out slow already, so count from there. */
    static double pauseAtDrop(double dropRpm, double pausedMs) {
        return pausedMs > MAX_PAUSE_MS ? Math.max(0, dropRpm) + PAUSE_DROP_RPM : PAUSE_DROP_RPM;
    }

    @Override
    public boolean isFinished() {
        return fedMs >= feedMs || balls >= FULL_LOAD || balls > 0 && fedMs - lastBallMs >= EMPTY_MS || total.milliseconds() >= feedMs + MAX_EXTRA_MS;
    }

    @Override
    public void end(boolean interrupted) {
        funnel.stop();
    }
}
