package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Shooter (flywheel). Motor "SHOOTER", its encoder cable in the encoder port with the same number.
 * <p>
 * Speed is set in flywheel RPM with setVelocity (speed control), so shots stay the same as the
 * battery drains. The encoder counts the MOTOR shaft, so a gearbox change changes how many ticks
 * one flywheel turn is: update {@link #TICKS_PER_FLYWHEEL_REV} whenever the gearbox changes, or the
 * same number suddenly spins the flywheel faster/slower.
 */
public class Shooter extends SubsystemBase {
    // 28 encoder ticks per motor turn x gearbox ratio (x any belt/gear ratio to the flywheel).
    // 6000 RPM goBILDA = 1:1 gearbox -> 28. (A 3.7:1 would be 103.6, a 5.2:1 would be 145.6.)
    public static double TICKS_PER_FLYWHEEL_REV = 28;

    // Flywheel RPM. Starting guess after the 6000 RPM gearbox swap (the old 1500 ticks/s was ~3200 RPM
    // on this gearbox and too fast). Tune on the field with operator dpad up/down, then copy the
    // number shown on telemetry here. Max possible is about 6000 with no load, keep well under it.
    public static double TARGET_RPM = 2400;
    public static final double RPM_STEP = 100;
    public static final double MAX_RPM = 5500;

    private final Telemetry telemetry;
    private final DcMotorEx flywheel;
    private boolean running = false;

    public Shooter(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        flywheel = hardwareMap.get(DcMotorEx.class, "SHOOTER");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void spinUp() {
        running = true;
        flywheel.setVelocity(rpmToTicksPerSecond(TARGET_RPM));
    }

    public void stop() {
        running = false;
        flywheel.setVelocity(0);
    }

    /** Changes the target by {@code deltaRpm}; applies right away if the shooter is spinning. */
    public void adjustRpm(double deltaRpm) {
        TARGET_RPM = Math.max(0, Math.min(MAX_RPM, TARGET_RPM + deltaRpm));
        if (running) {
            spinUp();
        }
    }

    public double getRpm() {
        return flywheel.getVelocity() * 60.0 / TICKS_PER_FLYWHEEL_REV;
    }

    private static double rpmToTicksPerSecond(double rpm) {
        return rpm * TICKS_PER_FLYWHEEL_REV / 60.0;
    }

    @Override
    public void periodic() {
        telemetry.addData("Shooter target RPM", "%.0f", TARGET_RPM);
        telemetry.addData("Shooter RPM", "%.0f", getRpm());
    }
}
