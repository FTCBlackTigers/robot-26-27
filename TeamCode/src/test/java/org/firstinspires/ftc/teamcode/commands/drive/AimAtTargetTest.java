package org.firstinspires.ftc.teamcode.commands.drive;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class AimAtTargetTest {
    private static final double DELTA = 1e-9;

    @Test
    public void noTargetMeansNoTurn() {
        assertEquals(0, AimAtTarget.turnPowerFor(10, false), DELTA);
    }

    @Test
    public void centeredTargetMeansNoTurn() {
        assertEquals(0, AimAtTarget.turnPowerFor(0, true), DELTA);
    }

    @Test
    public void insideToleranceCountsAsAimed() {
        // Tolerance is 1 degree, so 0.5 degrees off is already aimed
        assertEquals(0, AimAtTarget.turnPowerFor(0.5, true), DELTA);
        assertEquals(0, AimAtTarget.turnPowerFor(-0.5, true), DELTA);
    }

    @Test
    public void targetToTheRightTurnsClockwise() {
        // tx +10 deg * KP 0.02 = 0.2, inside the 0.08..0.5 clamp; negative = clockwise
        assertEquals(-0.2, AimAtTarget.turnPowerFor(10, true), DELTA);
    }

    @Test
    public void targetToTheLeftTurnsCounterclockwise() {
        assertEquals(0.2, AimAtTarget.turnPowerFor(-10, true), DELTA);
    }

    @Test
    public void smallErrorIsRaisedToMinimumPower() {
        // 2 deg * 0.02 = 0.04, below MIN_POWER 0.08, so it still moves
        assertEquals(-0.08, AimAtTarget.turnPowerFor(2, true), DELTA);
        assertEquals(0.08, AimAtTarget.turnPowerFor(-2, true), DELTA);
    }

    @Test
    public void largeErrorIsCappedAtMaximumPower() {
        // 100 deg * 0.02 = 2.0, capped at MAX_POWER so it never exceeds the cap
        assertEquals(-AimAtTarget.MAX_POWER, AimAtTarget.turnPowerFor(100, true), DELTA);
        assertEquals(AimAtTarget.MAX_POWER, AimAtTarget.turnPowerFor(-100, true), DELTA);
    }

    @Test
    public void boostGrowsWhileStuckNearTheTargetAndIsCapped() {
        assertEquals(0.05 + AimAtTarget.BOOST_PER_SECOND * 0.02, AimAtTarget.nextBoost(0.05, 3, 3, true, 0.02), DELTA);
        assertEquals(AimAtTarget.MAX_BOOST, AimAtTarget.nextBoost(AimAtTarget.MAX_BOOST, 3, 3, true, 0.02), DELTA);
    }

    @Test
    public void boostStartsOverWhenAimedPastTheTargetOrFarAway() {
        assertEquals(0, AimAtTarget.nextBoost(0.1, 0.5, 2, false, 0.02), DELTA);
        assertEquals(0, AimAtTarget.nextBoost(0.1, -2, 2, true, 0.02), DELTA);
        assertEquals(0, AimAtTarget.nextBoost(0.1, 20, 20, true, 0.02), DELTA);
    }
}
