package org.firstinspires.ftc.teamcode.util;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class DebouncedTest {
    private boolean input = false;
    private long time = 0;
    private final Debounced debounced = new Debounced(() -> input, 100, () -> time);

    private boolean at(long ms, boolean value) {
        time = ms;
        input = value;
        return debounced.getAsBoolean();
    }

    @Test
    public void turnsOnOnlyAfterStayingTrue() {
        assertFalse(at(0, false));
        assertFalse(at(10, true));
        assertFalse(at(90, true));
        assertTrue(at(100, true));
    }

    @Test
    public void flickerNeitherTurnsItOnNorOff() {
        for (int t = 0; t < 1000; t += 20) assertFalse(at(t, t % 40 == 0));
        at(1000, true);
        assertTrue(at(1200, true));
        for (int t = 1220; t < 2000; t += 20) assertTrue(at(t, t % 40 == 0));
    }

    @Test
    public void turnsOffAfterStayingFalse() {
        at(0, true);
        assertTrue(at(100, true));
        assertTrue(at(150, false));
        assertFalse(at(200, false));
    }
}
