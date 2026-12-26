package org.firstinspires.ftc.teamcode.commands.intake;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Funnel;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.function.BooleanSupplier;

/**
 * Feeds the balls to the shooter, but pauses the funnel until the flywheel is at speed. Every ball slows the flywheel. With the
 * funnel always on, 4 balls left within half a second on 2026-12-23: some hit the rim or fell short (battery was low too).
 * Finishes by itself after {@code feedMs} of feeding, pauses not counted, or {@link #MAX_EXTRA_MS} later than that in total.
 * Only the funnel: the intake stays off during a shot (team decision 2026-12-26). The driver can still hold RB to add it.
 */
public class FeedAtSpeed extends CommandBase {
    // 2026-12-23: with one limit of 100 the first ball went in and the next two, fed up to 100 RPM slow, fell short
    public static double PAUSE_DROP_RPM = 90;  // a ball slowed the flywheel by this much = pause
    public static double RESUME_DROP_RPM = 50; // back to this close = next ball (the encoder reads in steps of ~43 RPM)
    public static double RESUME_OVER_RPM = 80; // same, above the target: right after a ball the flywheel can overshoot, and the next one flies too far
    public static double MAX_PAUSE_MS = 2000;  // never gets back to speed (weak battery, stuck ball) = feed one ball anyway
    public static double MAX_EXTRA_MS = 3500;  // most time all pauses together may add
    // Full power: at 0.6 one ball went in, but with 4 loaded none came out (2026-12-23). Two balls can leave 0.1 s apart now
    public static double FUNNEL_POWER = 1.0;

    private final Funnel funnel;
    private final Shooter shooter;
    private final double feedMs;
    private final BooleanSupplier mayFeed;
    private final ElapsedTime total = new ElapsedTime();
    private final ElapsedTime loop = new ElapsedTime();
    private double fedMs, pausedMs, waitedMs, lastBallMs;
    private double pauseAtDrop = PAUSE_DROP_RPM;
    private boolean feeding;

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

    /** Milliseconds the funnel ran in the last shot. */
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

    public void clearTimes() {
        lastBallMs = 0;
        fedMs = 0;
        pausedMs = 0;
        waitedMs = 0;
    }

    @Override
    public void initialize() {
        clearTimes();
        feeding = false; // the first ball waits for the exact speed too
        total.reset();
        loop.reset();
    }

    @Override
    public void execute() {
        double dt = loop.milliseconds();
        loop.reset();
        if (!mayFeed.getAsBoolean()) {
            feeding = false;
            funnel.stop();
            return;
        }
        // With a dead encoder the speed reads 0, so there is nothing to wait for
        boolean wasFeeding = feeding;
        double drop = shooter.getTargetRpm() - shooter.getRpm();
        // Before 2026-12-26 every ball after the first give-up went without waiting: random weak shots, mostly on a low battery
        if (!feeding) pauseAtDrop = pauseAtDrop(drop, pausedMs);
        feeding = shouldFeed(feeding, drop, shooter.isEncoderBroken(), pausedMs, pauseAtDrop);
        if (wasFeeding && !feeding) lastBallMs = fedMs;
        if (feeding) {
            funnel.transfer(FUNNEL_POWER);
            fedMs += dt;
            pausedMs = 0; // the next ball waits again
        } else {
            funnel.stop();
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
        return fedMs >= feedMs || total.milliseconds() >= feedMs + MAX_EXTRA_MS;
    }

    @Override
    public void end(boolean interrupted) {
        funnel.stop();
    }
}
