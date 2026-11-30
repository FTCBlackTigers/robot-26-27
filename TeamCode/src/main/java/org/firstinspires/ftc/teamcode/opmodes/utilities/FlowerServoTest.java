package org.firstinspires.ftc.teamcode.opmodes.utilities;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Finds the "flower" servo positions. Needs only the servo.
 * gamepad1: dpad up/down = +/-0.05, dpad right/left = +/-0.01, A = go to 0, B = go to 1, Y = go to 0.5.
 * Write the two numbers you want into Flower.CLOSED / Flower.OPEN.
 */
@TeleOp(name = "Flower Servo Test", group = "Utilities")
public class FlowerServoTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo flower = hardwareMap.get(Servo.class, "flower");
        double position = 0.5;

        telemetry.addLine("Press START. The servo moves to 0.5 first.");
        telemetry.update();
        waitForStart();

        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            if (up && !lastUp) position += 0.05;
            if (down && !lastDown) position -= 0.05;
            if (right && !lastRight) position += 0.01;
            if (left && !lastLeft) position -= 0.01;
            lastUp = up; lastDown = down; lastLeft = left; lastRight = right;
            if (gamepad1.a) position = 0.0;
            if (gamepad1.b) position = 1.0;
            if (gamepad1.y) position = 0.5;
            position = Math.max(0.0, Math.min(1.0, position));

            flower.setPosition(position);
            telemetry.addData("Flower position", "%.2f", position);
            telemetry.addLine("dpad up/down +/-0.05, right/left +/-0.01, A=0 B=1 Y=0.5");
            telemetry.update();
            idle();
        }
    }
}
