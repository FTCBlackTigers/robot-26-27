package org.firstinspires.ftc.teamcode.commands.intake;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Funnel;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Feeds the balls to the shooter, but pauses the funnel while the flywheel is too slow. Every ball slows the flywheel. With the
 * funnel always on, 4 balls left within half a second on 2026-12-23: some hit the rim or fell short (battery was low too).
 * Finishes by itself after {@code feedMs} of feeding, pauses not counted, or after {@link #MAX_MS} in total.
 */
public class FeedAtSpeed extends CommandBase {
    // 2026-12-23: with one limit of 100 the first ball went in and the next two, fed up to 100 RPM slow, fell short
    public static double PAUSE_DROP_RPM = 90;  // a ball slowed the flywheel by this much = pause
    public static double RESUME_DROP_RPM = 50; // back to this close = next ball (the encoder reads in steps of ~43 RPM)
    public static double MAX_PAUSE_MS = 1500;  // never gets back to speed (weak battery, stuck ball) = feed anyway
    public static double MAX_MS = 6000;
    public static double FUNNEL_POWER = 0.6;   // at full power two balls left 0.1 s apart, too quick to pause in between

    private final Funnel funnel;
    private final Shooter shooter;
    private final double feedMs;
    private final ElapsedTime total = new ElapsedTime();
    private final ElapsedTime loop = new ElapsedTime();
    private double fedMs, pausedMs;
    private boolean feeding;

    public FeedAtSpeed(Funnel funnel, Shooter shooter, long feedMs) {
        this.funnel = funnel;
        this.shooter = shooter;
        this.feedMs = feedMs;
        addRequirements(funnel); // not the shooter: ShooterCommand is running it
    }

    @Override
    public void initialize() {
        fedMs = 0;
        pausedMs = 0;
        feeding = false; // the first ball waits for the exact speed too
        total.reset();
        loop.reset();
    }

    @Override
    public void execute() {
        double dt = loop.milliseconds();
        loop.reset();
        // With a dead encoder the speed reads 0, so there is nothing to wait for
        feeding = shouldFeed(feeding, shooter.getTargetRpm() - shooter.getRpm(), shooter.isEncoderBroken(), pausedMs);
        if (feeding) {
            funnel.transfer(FUNNEL_POWER);
            fedMs += dt;
            if (pausedMs <= MAX_PAUSE_MS) pausedMs = 0; // once it gave up waiting, it keeps feeding
        } else {
            funnel.stop();
            pausedMs += dt;
        }
    }

    static boolean shouldFeed(boolean feeding, double dropRpm, boolean encoderBroken, double pausedMs) {
        return encoderBroken || dropRpm < (feeding ? PAUSE_DROP_RPM : RESUME_DROP_RPM) || pausedMs > MAX_PAUSE_MS;
    }

    @Override
    public boolean isFinished() {
        return fedMs >= feedMs || total.milliseconds() >= MAX_MS;
    }

    @Override
    public void end(boolean interrupted) {
        funnel.stop();
    }
}
