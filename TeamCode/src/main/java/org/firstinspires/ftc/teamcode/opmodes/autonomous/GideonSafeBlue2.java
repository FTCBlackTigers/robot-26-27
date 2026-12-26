package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** {@link GideonSafe} for the blue alliance: starts at the FAR wall next to the garden, so the partner can have the normal spot. */
@Autonomous(name = "Gideon SAFE BLUE 2 (start by garden)", group = "Autonomous")
public class GideonSafeBlue2 extends GideonSafe {
    public GideonSafeBlue2() {
        super(true, true);
    }
}
