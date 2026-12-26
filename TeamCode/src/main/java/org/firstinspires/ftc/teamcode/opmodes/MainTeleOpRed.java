package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** {@link MainTeleOp} for the red alliance. */
@TeleOp(name = MainTeleOpRed.NAME, group = "Competition")
public class MainTeleOpRed extends MainTeleOp {
    /** Also used by the red autos, so the Driver Station selects this TeleOp after them. */
    public static final String NAME = "Main TeleOp RED";

    public MainTeleOpRed() {
        super(true);
    }
}
