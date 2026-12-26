package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOpBlue;

/** {@link GideonSafe} for the blue alliance: starts at the FAR wall with the intake pointing at the blue wall. */
@Autonomous(name = "Gideon SAFE BLUE (shoot + park)", group = "Autonomous", preselectTeleOp = MainTeleOpBlue.NAME)
public class GideonSafeBlue extends GideonSafe {
    public GideonSafeBlue() {
        super(true, false);
    }
}
