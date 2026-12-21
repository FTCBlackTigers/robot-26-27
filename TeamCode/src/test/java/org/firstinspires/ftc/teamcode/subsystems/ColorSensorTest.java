package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ColorSensorTest {
    private static ColorSensor.Ball at(double distance, double r, double g, double b) {
        return ColorSensor.classify(distance, ColorSensor.hueOf(r, g, b));
    }

    @Test
    public void hueOfPureColors() {
        assertEquals(0, ColorSensor.hueOf(1, 0, 0), 1e-9);
        assertEquals(60, ColorSensor.hueOf(1, 1, 0), 1e-9);
        assertEquals(240, ColorSensor.hueOf(0, 0, 1), 1e-9);
        assertEquals(300, ColorSensor.hueOf(1, 0, 1), 1e-9);
    }

    // Typical raw readings of this sensor: green reads strong, so yellow looks greenish and blue looks cyan
    @Test
    public void tellsTheBallsApart() {
        assertEquals(ColorSensor.Ball.YELLOW, at(1, 0.361, 0.524, 0.113));
        assertEquals(ColorSensor.Ball.RED, at(1, 0.561, 0.232, 0.114));
        assertEquals(ColorSensor.Ball.BLUE, at(1, 0.143, 0.427, 0.429));
    }

    @Test
    public void nothingCloseOrNoColorIsNoBall() {
        assertEquals(ColorSensor.Ball.NONE, at(ColorSensor.BALL_DISTANCE_IN + 1, 0.561, 0.232, 0.114));
        assertEquals(ColorSensor.Ball.NONE, at(Double.NaN, 0.561, 0.232, 0.114));
        assertEquals(ColorSensor.Ball.NONE, at(1, 0, 0, 0));
    }

    /** Failed I2C reads are all zeros; one real reading means it's back. */
    @Test
    public void manyZeroReadsInARowMeanDead() {
        int zeros = 0;
        for (int i = 0; i < ColorSensor.DEAD_READS; i++) {
            assertFalse(ColorSensor.isDead(zeros));
            zeros = ColorSensor.countZeroReads(zeros, 0, 0, 0, 0);
        }
        assertTrue(ColorSensor.isDead(zeros));
        assertFalse(ColorSensor.isDead(ColorSensor.countZeroReads(zeros, 0.01, 0.02, 0.01, 30)));
    }
}
