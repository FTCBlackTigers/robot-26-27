package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Positional servo "flower" with two positions. Find the real numbers with
 * Utilities > "Flower Servo Test", then put them in CLOSED / OPEN.
 * If it isn't in the configuration (it may be off the robot since 2026-12-23), everything else still runs.
 */
public class Flower extends SubsystemBase {
    public static final double CLOSED = 0.0;
    public static final double OPEN = 1.0;

    private final Telemetry telemetry;
    private final Servo flower; // null when not configured
    private boolean open = false;

    public Flower(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        flower = hardwareMap.tryGet(Servo.class, "flower");
        // Note: this moves the servo to CLOSED at INIT.
        close();
    }

    public void open() {
        if (flower != null) flower.setPosition(OPEN);
        open = true;
    }

    public void close() {
        if (flower != null) flower.setPosition(CLOSED);
        open = false;
    }

    public void toggle() {
        if (open) close(); else open();
    }

    public boolean isOpen() {
        return open;
    }

    @Override
    public void periodic() {
        if (flower == null) {
            telemetry.addData("Flower", "not in the configuration");
            return;
        }
        telemetry.addData("Flower", "%s (%.2f)", open ? "OPEN" : "CLOSED", flower.getPosition());
    }
}
