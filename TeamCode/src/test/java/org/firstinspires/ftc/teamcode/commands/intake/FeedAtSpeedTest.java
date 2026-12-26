package org.firstinspires.ftc.teamcode.commands.intake;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class FeedAtSpeedTest {
    @Test
    public void pausesUntilTheFlywheelIsAtSpeed() {
        assertTrue(FeedAtSpeed.shouldFeed(true, 70, false, 0));
        assertFalse(FeedAtSpeed.shouldFeed(true, 100, false, 0)); // a ball slowed it
        assertFalse(FeedAtSpeed.shouldFeed(false, 70, false, 600)); // not back yet
        assertTrue(FeedAtSpeed.shouldFeed(false, 40, false, 600));
        assertFalse(FeedAtSpeed.shouldFeed(false, -150, false, 0)); // overshot after a ball: the next one would fly too far
        assertTrue(FeedAtSpeed.shouldFeed(false, -60, false, 0));
        assertTrue(FeedAtSpeed.shouldFeed(true, -150, false, 0)); // already feeding: no stuttering
        assertTrue(FeedAtSpeed.shouldFeed(false, 400, false, 1501)); // never recovers
        assertTrue(FeedAtSpeed.shouldFeed(false, 2300, true, 0)); // dead encoder
    }
}
