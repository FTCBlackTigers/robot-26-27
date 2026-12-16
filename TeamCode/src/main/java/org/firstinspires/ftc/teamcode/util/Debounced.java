package org.firstinspires.ftc.teamcode.util;

import java.util.function.BooleanSupplier;
import java.util.function.LongSupplier;

/**
 * A condition that only changes after it has stayed changed for a moment. Without it, a tag that flickers or a speed
 * that wobbles around its limit would make the controller buzz nonstop. Read it once per loop (a Trigger does).
 */
public class Debounced implements BooleanSupplier {
    private final BooleanSupplier condition;
    private final long holdMs;
    private final LongSupplier clockMs;
    private boolean state = false;
    private long lastAgreedMs; // last time the condition matched the state

    public Debounced(BooleanSupplier condition, long holdMs) {
        this(condition, holdMs, () -> System.nanoTime() / 1_000_000);
    }

    /** With a fake clock, for unit tests. */
    Debounced(BooleanSupplier condition, long holdMs, LongSupplier clockMs) {
        this.condition = condition;
        this.holdMs = holdMs;
        this.clockMs = clockMs;
        lastAgreedMs = clockMs.getAsLong();
    }

    @Override
    public boolean getAsBoolean() {
        long now = clockMs.getAsLong();
        if (condition.getAsBoolean() == state) {
            lastAgreedMs = now;
        } else if (now - lastAgreedMs >= holdMs) {
            state = !state;
            lastAgreedMs = now;
        }
        return state;
    }
}
