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
    /**
     * Arm down, higher number = lower. At 1.0 the tip got stuck on the flower's bottom ring (2026-12-27; the ring is 0.43 in thick, the
     * opening above it ends at 3.55 in). 0.96 is a guess, about 1-2 in higher at the tip. Tune it with operator RB / LB in TeleOp
     * and copy the number from telemetry here: changes there are lost when the app restarts.
     */
    public static double OPEN = 0.96;
    static final double LOWEST = 1.0, HIGHEST = 0.8; // limits for that tuning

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
        open = true;
        send();
    }

    public void close() {
        open = false;
        send();
    }

    private void send() {
        if (flower != null) flower.setPosition(open ? OPEN : CLOSED);
    }

    /** Moves the "down" position. Only while the arm is down, so you see what you change. */
    public void adjustDown(double delta) {
        if (!open) return;
        OPEN = Math.max(HIGHEST, Math.min(LOWEST, OPEN + delta));
        send();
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
        // Every loop, not only when the button is pressed: a hub that stops answering for a moment (low battery) loses the
        // command, and the arm then never moved until the next press. Cheap: the SDK passes the same position on only every 0.5 s
        send();
        // What it was told, not where it is: the servo doesn't report back. Text changes but the arm doesn't = wiring, power or the servo
        telemetry.addData("Flower arm told to be", "%s (down = %.2f, operator RB higher / LB lower)", open ? "DOWN" : "UP", OPEN);
    }
}
