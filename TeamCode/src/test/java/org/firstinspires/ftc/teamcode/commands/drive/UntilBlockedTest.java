package org.firstinspires.ftc.teamcode.commands.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

import org.junit.Test;

public class UntilBlockedTest {
    private long time = 0;
    private boolean still = true;
    private final UntilBlocked command = new UntilBlocked(() -> still, () -> time);

    /** Runs 20 ms loops. Returns after how many ms it finished, or -1. */
    private long run(long ms) {
        for (long t = 20; t <= ms; t += 20) {
            time += 20;
            command.execute();
            if (command.isFinished()) return t;
        }
        return -1;
    }

    @Test
    public void waitingInInitDoesNotCount() {
        time += 60_000; // built during INIT, START a minute later
        command.initialize();
        assertEquals(600, run(2000), 20);
    }

    @Test
    public void aMovingRobotIsNotBlocked() {
        command.initialize();
        assertEquals(-1, run(300));
        still = false;
        assertEquals(-1, run(3000));
        still = true;
        assertEquals(200, run(1000), 20);
    }

    @Test
    public void oneSlowLoopIsNotBlocked() {
        command.initialize();
        time += 3000;
        command.execute();
        assertFalse(command.isFinished());
    }
}
