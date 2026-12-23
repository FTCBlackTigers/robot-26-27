package org.firstinspires.ftc.teamcode.commands.intake;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class FeedAtSpeedTest {
    @Test
    public void pausesOnlyWhileTheFlywheelIsSlow() {
        assertTrue(FeedAtSpeed.shouldFeed(20, false, 0));
        assertTrue(FeedAtSpeed.shouldFeed(-150, false, 0)); // too fast isn't a reason to wait
        assertFalse(FeedAtSpeed.shouldFeed(400, false, 0));
        assertFalse(FeedAtSpeed.shouldFeed(400, false, 600));
        assertTrue(FeedAtSpeed.shouldFeed(400, false, 701)); // never recovers
        assertTrue(FeedAtSpeed.shouldFeed(2300, true, 0)); // dead encoder
    }
}
