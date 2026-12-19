package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class DrivetrainHeadingHoldTest {
    @Test
    public void onTargetMeansNoTurn() {
        assertEquals(0, Drivetrain.holdTurnPower(1, 1), 1e-9);
    }

    @Test
    public void turnsBackTowardTheHeldHeading() {
        // Drifted clockwise (heading below the target): turn counterclockwise, +
        assertTrue(Drivetrain.holdTurnPower(0, -0.1) > 0);
        assertTrue(Drivetrain.holdTurnPower(0, 0.1) < 0);
    }

    @Test
    public void takesTheShortWayAcross180() {
        double power = Drivetrain.holdTurnPower(Math.toRadians(-179), Math.toRadians(179));
        assertEquals(Math.toRadians(2) * Drivetrain.HOLD_KP, power, 1e-9);
    }

    @Test
    public void bigErrorIsCapped() {
        assertEquals(Drivetrain.HOLD_MAX_POWER, Drivetrain.holdTurnPower(2, 0), 1e-9);
        assertEquals(-Drivetrain.HOLD_MAX_POWER, Drivetrain.holdTurnPower(-2, 0), 1e-9);
    }
}
