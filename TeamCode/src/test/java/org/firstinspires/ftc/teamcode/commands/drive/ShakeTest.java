package org.firstinspires.ftc.teamcode.commands.drive;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class ShakeTest {
    @Test
    public void atTheFlowerBackThenLongerForward() {
        assertEquals(-1, Shake.forwardAt(0), 0);
        assertEquals(1, Shake.forwardAt(Shake.BACK_MS + 1), 0);
        assertEquals(-1, Shake.forwardAt(Shake.BACK_MS + Shake.FORWARD_MS + 1), 0);
    }

    @Test
    public void rightLeftForwardBackAndAgain() {
        double[][] expected = {{0, -1}, {0, 1}, {1, 0}, {-1, 0}, {0, -1}};
        double forward = 0, left = 0;
        for (int i = 0; i < expected.length; i++) {
            double[] move = Shake.moveAt((i + 0.5) * Shake.STEP_MS);
            assertArrayEquals(expected[i], move, 0);
            if (i < 4) {
                forward += move[0];
                left += move[1];
            }
        }
        assertEquals(0, forward, 0);
        assertEquals(0, left, 0);
    }
}
