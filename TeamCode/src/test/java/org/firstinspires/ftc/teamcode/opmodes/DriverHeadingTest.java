package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class DriverHeadingTest {
    /** Every SAFE auto ends with the intake toward its own start wall, which is to the drivers' right. */
    @Test
    public void afterTheSafeAutoTheIntakePointsToTheDriversRight() {
        assertEquals(-90, Math.toDegrees(MainTeleOp.driverHeading(Math.toRadians(-90), true)), 1e-9);
        assertEquals(-90, Math.toDegrees(MainTeleOp.driverHeading(Math.toRadians(90), false)), 1e-9);
    }
}
