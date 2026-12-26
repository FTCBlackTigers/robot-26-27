package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShooterCorrectionTest {
    @Test
    public void pushesHarderOnlyAfterABall() {
        double spinUp = Shooter.correction(300, 0, false), afterBall = Shooter.correction(300, 0, true);
        assertEquals(300 * Shooter.KP, spinUp, 1e-9);
        assertTrue(afterBall > 2 * spinUp);
        // Too fast: the same gentle correction as always
        assertEquals(Shooter.correction(-200, 0.1, false), Shooter.correction(-200, 0.1, true), 1e-9);
    }
}
