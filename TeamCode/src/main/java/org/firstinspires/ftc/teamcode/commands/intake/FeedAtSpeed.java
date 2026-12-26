package org.firstinspires.ftc.teamcode.commands.intake;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Funnel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.function.BooleanSupplier;

/**
 * Feeds the balls to the shooter, but pauses the funnel while the flywheel is too slow. Every ball slows the flywheel. With the
 * funnel always on, 4 balls left within half a second on 2026-12-23: some hit the rim or fell short (battery was low too).
 * Finishes by itself after {@code feedMs} of feeding, pauses not counted, or {@link #MAX_EXTRA_MS} later than that in total.
 * {@link #shakingLoose()} also frees balls that got stuck at the intake wheels.
 */
public class FeedAtSpeed extends CommandBase {
    // 2026-12-23: with one limit of 100 the first ball went in and the next two, fed up to 100 RPM slow, fell short
    public static double PAUSE_DROP_RPM = 90;  // a ball slowed the flywheel by this much = pause
    public static double RESUME_DROP_RPM = 50; // back to this close = next ball (the encoder reads in steps of ~43 RPM)
    public static double MAX_PAUSE_MS = 1000;  // never gets back to speed (weak battery, stuck ball) = feed anyway
    public static double MAX_EXTRA_MS = 3500;  // most time all pauses together may add

    // On 2026-12-26 two balls went in and the other two stayed at the green intake wheels, which kept turning inward. Not yet run
    // on the robot. Balls fall out the front: lower SHAKE_MS. They stay stuck: raise it.
    public static double SHAKE_AFTER_MS = 700; // fed this long without a ball leaving = intake backward for a moment
    public static double SHAKE_MS = 150;
    // Full power: at 0.6 one ball went in, but with 4 loaded none came out (2026-12-23). Two balls can leave 0.1 s apart now
    public static double FUNNEL_POWER = 1.0;

    private final Funnel funnel;
    private final Intake intake;
    private final Shooter shooter;
    private final double feedMs;
    private final BooleanSupplier mayFeed;
    private final ElapsedTime total = new ElapsedTime();
    private final ElapsedTime loop = new ElapsedTime();
    private double fedMs, pausedMs, waitedMs, lastBallMs;
    private boolean feeding;
    private boolean shakeLoose = false;

    public FeedAtSpeed(Funnel funnel, Intake intake, Shooter shooter, long feedMs) {
        this(funnel, intake, shooter, feedMs, () -> true);
    }

    /** @param mayFeed while false nothing is fed, whatever the flywheel does (e.g. the driver is driving) */
    public FeedAtSpeed(Funnel funnel, Intake intake, Shooter shooter, long feedMs, BooleanSupplier mayFeed) {
        this.mayFeed = mayFeed;
        this.intake = intake;
        this.funnel = funnel;
        this.shooter = shooter;
        this.feedMs = feedMs;
        // Not the shooter: ShooterCommand is running it. Not the intake: the driver pressing it must not cancel the shot
        addRequirements(funnel);
    }

    /** For autos: nobody can press eject there. In TeleOp it would push balls out while the operator is collecting. */
    public FeedAtSpeed shakingLoose() {
        shakeLoose = true;
        return this;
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
            intake.stop();
            return;
        }
        // With a dead encoder the speed reads 0, so there is nothing to wait for
        boolean wasFeeding = feeding;
        feeding = shouldFeed(feeding, shooter.getTargetRpm() - shooter.getRpm(), shooter.isEncoderBroken(), pausedMs);
        if (wasFeeding && !feeding) lastBallMs = fedMs;
        if (feeding) {
            funnel.transfer(FUNNEL_POWER);
            if (shakeLoose && isShakeTime(fedMs - lastBallMs)) intake.outtake();
            else intake.intake(); // pushes the balls behind up to the funnel
            fedMs += dt;
            if (pausedMs <= MAX_PAUSE_MS) pausedMs = 0; // once it gave up waiting, it keeps feeding
        } else {
            funnel.stop();
            // Pauses too, so it doesn't push the balls against the stopped funnel. It kept running on 2026-12-26, and in two autos
            // only 2 of 4 balls came out (probably jammed). With this pause all 4 went in on 2026-12-23
            intake.stop();
            pausedMs += dt;
            waitedMs += dt;
        }
    }

    static boolean shouldFeed(boolean feeding, double dropRpm, boolean encoderBroken, double pausedMs) {
        return encoderBroken || dropRpm < (feeding ? PAUSE_DROP_RPM : RESUME_DROP_RPM) || pausedMs > MAX_PAUSE_MS;
    }

    /** Pure math, unit tested: forward for SHAKE_AFTER_MS, backward for SHAKE_MS, and again. */
    static boolean isShakeTime(double msSinceBall) {
        return msSinceBall % (SHAKE_AFTER_MS + SHAKE_MS) >= SHAKE_AFTER_MS;
    }

    @Override
    public boolean isFinished() {
        return fedMs >= feedMs || total.milliseconds() >= feedMs + MAX_EXTRA_MS;
    }

    @Override
    public void end(boolean interrupted) {
        funnel.stop();
        intake.stop();
    }
}
