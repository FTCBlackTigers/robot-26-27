package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShootingCalcTest {
    private static final double DELTA = 1e-9;
    private static final ShootParams[] TABLE = {
            new ShootParams(20, 2000), new ShootParams(40, 2400), new ShootParams(80, 3600),
    };

    @Test
    public void measuredDistancesGiveTheMeasuredRpm() {
        for (ShootParams row : TABLE) {
            assertEquals(row.getVelocity(), shootingCalc.getRPM(row.getDistance(), TABLE), DELTA);
        }
    }

    @Test
    public void blendsBetweenTheTwoNearestRows() {
        assertEquals(2200, shootingCalc.getRPM(30, TABLE), DELTA);
        assertEquals(3000, shootingCalc.getRPM(60, TABLE), DELTA);
    }

    @Test
    public void keepsTheEndRpmOutsideTheTable() {
        assertEquals(2000, shootingCalc.getRPM(5, TABLE), DELTA);
        assertEquals(3600, shootingCalc.getRPM(200, TABLE), DELTA);
    }

    @Test
    public void noDistanceOrTooFewRowsIsNaN() {
        assertTrue(Double.isNaN(shootingCalc.getRPM(-1, TABLE)));
        assertTrue(Double.isNaN(shootingCalc.getRPM(Double.NaN, TABLE)));
        assertTrue(Double.isNaN(shootingCalc.getRPM(30, new ShootParams[0])));
        assertTrue(Double.isNaN(shootingCalc.getRPM(30, new ShootParams[]{new ShootParams(30, 2500)})));
    }

    @Test
    public void inRangeOnlyNearMeasuredDistances() {
        assertTrue(shootingCalc.inRange(20, TABLE));
        assertTrue(shootingCalc.inRange(81, TABLE));
        assertFalse(shootingCalc.inRange(17, TABLE));
        assertFalse(shootingCalc.inRange(83, TABLE));
        assertFalse(shootingCalc.inRange(-1, TABLE));
        assertFalse(shootingCalc.inRange(30, new ShootParams[0]));
    }

    /** Catches a typo when filling in the real table: rows must go from closest to farthest. */
    @Test
    public void realTableIsSortedByDistance() {
        for (int i = 1; i < shootingCalc.TABLE.length; i++) {
            assertTrue("row " + i, shootingCalc.TABLE[i].getDistance() > shootingCalc.TABLE[i - 1].getDistance());
        }
    }
}
