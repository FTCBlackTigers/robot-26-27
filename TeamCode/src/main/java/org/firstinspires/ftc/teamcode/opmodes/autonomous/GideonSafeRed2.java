package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOpRed;

/** {@link GideonSafe} for the red alliance: starts at the AUDIENCE wall next to the garden, so the partner can have the normal spot. */
@Autonomous(name = "Gideon SAFE RED 2 (start by garden)", group = "Autonomous", preselectTeleOp = MainTeleOpRed.NAME)
public class GideonSafeRed2 extends GideonSafe {
    public GideonSafeRed2() {
        super(false, true);
    }
}
