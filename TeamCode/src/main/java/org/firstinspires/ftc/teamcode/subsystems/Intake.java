package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Intake motor, named INTAKE in the Driver Station configuration.
 */
public class Intake extends SubsystemBase {
    private final Telemetry telemetry;

    private final DcMotorEx motor;

    public Intake(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        motor = hardwareMap.get(DcMotorEx.class, "INTAKE");
        // Without this, intake() pushed balls out (2026-12-27: driver LB, then "outtake", was the one that pulled in; eject and arm
        // down were wrong). If driver LB pushes balls out: change this one line, not the commands
        motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // A previous OpMode may have left an encoder/position mode selected.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stop();
    }

    public void intake() {
        motor.setPower(1);
    }

    public void outtake() {
        motor.setPower(-1);
    }

    public void stop() {
        motor.setPower(0);
    }

    @Override
    public void periodic() {
        telemetry.addData("Intake power", motor.getPower());
    }
}
