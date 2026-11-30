
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Funnel extends SubsystemBase {

    private final Telemetry telemetry;
    private final DcMotorEx funnel;

    public Funnel(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        funnel = hardwareMap.get(DcMotorEx.class, "INTAKE2");
        funnel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // A previous OpMode may have left an encoder/position mode selected.
        funnel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stop();
    }

    public void stop() {
        funnel.setPower(0);
    }

    public void transfer() {
        funnel.setPower(1);
    }

    public void transfer_out() {
        funnel.setPower(-1);
    }
}
