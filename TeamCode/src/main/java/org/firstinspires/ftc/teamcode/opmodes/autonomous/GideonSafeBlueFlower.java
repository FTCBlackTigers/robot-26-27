package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOpBlue;

/** {@link GideonSafeRedFlower} for the blue alliance: starts at the FAR wall and collects the flower on the AUDIENCE wall. */
@Autonomous(name = "Gideon SAFE BLUE + FLOWER (shoot, flower, shoot, park)", group = "Autonomous", preselectTeleOp = MainTeleOpBlue.NAME)
public class GideonSafeBlueFlower extends GideonSafeRedFlower {
    public GideonSafeBlueFlower() {
        super(true);
    }
}
