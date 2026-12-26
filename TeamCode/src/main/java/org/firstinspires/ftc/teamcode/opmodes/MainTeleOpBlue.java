package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** {@link MainTeleOp} for the blue alliance. */
@TeleOp(name = MainTeleOpBlue.NAME, group = "Competition")
public class MainTeleOpBlue extends MainTeleOp {
    /** Also used by the blue autos, so the Driver Station selects this TeleOp after them. */
    public static final String NAME = "Main TeleOp BLUE";

    public MainTeleOpBlue() {
        super(false);
    }
}
