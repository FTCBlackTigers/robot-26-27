package org.firstinspires.ftc.teamcode.commands.automations;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class DriverGateTest {
    private boolean driving, settled;
    private final AimAndShoot.DriverGate gate = new AimAndShoot.DriverGate(() -> driving, () -> settled);

    @Test
    public void openWhenTheDriverNeverDrives() {
        assertTrue(gate.getAsBoolean()); // even if the aim flickers: the shot already checked it once
    }

    @Test
    public void afterDrivingItStaysClosedUntilStillAndAimed() {
        driving = true;
        assertFalse(gate.getAsBoolean());
        driving = false; // stick released, the robot still rolls
        assertFalse(gate.getAsBoolean());
        settled = true;
        assertTrue(gate.getAsBoolean());
        settled = false;
        assertTrue(gate.getAsBoolean());
    }
}
