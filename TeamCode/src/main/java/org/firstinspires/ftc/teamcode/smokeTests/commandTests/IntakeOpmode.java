package org.firstinspires.ftc.teamcode.smokeTests.commandTests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;

@TeleOp(name = "Smoke: Intake", group = "Smoke Tests")
public class IntakeOpmode extends CommandOpMode {
    @Override
    public void initialize() {
        IntakeTest robot = new IntakeTest(hardwareMap, telemetry);
        robot.configureTeleOp(gamepad1);
    }

    @Override
    public void run() {
        // Runs the command scheduler, which calls every subsystem's periodic() (that's where
        // telemetry lines are added)
        super.run();
        telemetry.update();
    }
}
