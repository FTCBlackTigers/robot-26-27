package org.firstinspires.ftc.teamcode.commands.drive;

import com.seattlesolvers.solverslib.command.CommandBase;

import java.util.function.BooleanSupplier;
import java.util.function.LongSupplier;

/**
 * Finishes when the robot has been standing still for {@link #HOLD_MS}, not counting the first {@link #GRACE_MS}.
 * <p>
 * All times count from initialize(), so never keep a timer from when the command was built: autos are built during INIT.
 * On 2026-12-23 that timer had already run out at START, so the robot counted as blocked before it moved, skipped its first
 * path and never saw the goal. One slow loop counts as at most {@link #MAX_LOOP_MS} for the same reason.
 */
public class UntilBlocked extends CommandBase {
    static final long GRACE_MS = 400; // time to get moving. Together with HOLD_MS shorter than WallGuard's 0.7 s
    static final long HOLD_MS = 200;
    static final long MAX_LOOP_MS = 150;

    private final BooleanSupplier still;
    private final LongSupplier clockMs;
    private long lastMs, runMs, stillMs;

    public UntilBlocked(BooleanSupplier still) {
        this(still, () -> System.nanoTime() / 1_000_000);
    }

    /** With a fake clock, for unit tests. */
    UntilBlocked(BooleanSupplier still, LongSupplier clockMs) {
        this.still = still;
        this.clockMs = clockMs;
    }

    @Override
    public void initialize() {
        lastMs = clockMs.getAsLong();
        runMs = 0;
        stillMs = 0;
    }

    @Override
    public void execute() {
        long now = clockMs.getAsLong();
        long dt = Math.min(now - lastMs, MAX_LOOP_MS);
        lastMs = now;
        runMs += dt;
        stillMs = runMs > GRACE_MS && still.getAsBoolean() ? stillMs + dt : 0;
    }

    @Override
    public boolean isFinished() {
        return stillMs >= HOLD_MS;
    }
}
