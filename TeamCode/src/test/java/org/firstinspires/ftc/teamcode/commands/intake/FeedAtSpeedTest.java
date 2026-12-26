package org.firstinspires.ftc.teamcode.commands.intake;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class FeedAtSpeedTest {
    @Test
    public void shakesOnlyAfterAWhileWithoutABall() {
        assertFalse(FeedAtSpeed.isShakeTime(0));
        assertFalse(FeedAtSpeed.isShakeTime(690));
        assertTrue(FeedAtSpeed.isShakeTime(710));
        assertFalse(FeedAtSpeed.isShakeTime(860)); // forward again
        assertTrue(FeedAtSpeed.isShakeTime(1560)); // still nothing: once more
    }

    @Test
    public void pausesOnlyWhileTheFlywheelIsSlow() {
        assertTrue(FeedAtSpeed.shouldFeed(true, 70, false, 0));
        assertFalse(FeedAtSpeed.shouldFeed(true, 100, false, 0)); // a ball slowed it
        assertFalse(FeedAtSpeed.shouldFeed(false, 70, false, 600)); // not back yet
        assertTrue(FeedAtSpeed.shouldFeed(false, 40, false, 600));
        assertTrue(FeedAtSpeed.shouldFeed(false, -150, false, 0)); // too fast isn't a reason to wait
        assertTrue(FeedAtSpeed.shouldFeed(false, 400, false, 1501)); // never recovers
        assertTrue(FeedAtSpeed.shouldFeed(false, 2300, true, 0)); // dead encoder
    }
}
