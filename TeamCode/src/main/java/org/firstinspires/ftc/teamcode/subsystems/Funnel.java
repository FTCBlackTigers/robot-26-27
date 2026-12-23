
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Funnel / transfer: moves balls from the intake to the shooter. Motor "INTAKE2". */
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

    /** Toward the shooter. Negative on purpose: seen on the robot 2026-12-16 (power -1.0 while balls went in). */
    public void transfer() {
        funnel.setPower(-1);
    }

    /** Toward the shooter, slower (0-1): more time between two balls. */
    public void transfer(double power) {
        funnel.setPower(-power);
    }

    /** Away from the shooter. */
    public void transfer_out() {
        funnel.setPower(1);
    }

    @Override
    public void periodic() {
        telemetry.addData("Funnel power", "%.1f", funnel.getPower());
    }
}
