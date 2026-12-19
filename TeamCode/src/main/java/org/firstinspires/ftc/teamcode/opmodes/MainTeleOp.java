package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;

/**
 * Main driver-controlled OpMode. Everything (subsystems, controls) lives in {@link Robot};
 * see {@link Robot#configureTeleOp} for the button map.
 */
@TeleOp(name = "Main TeleOp", group = "Competition")
public class MainTeleOp extends CommandOpMode {
    private Robot robot;

    @Override
    public void initialize() {
        robot = new Robot(hardwareMap, telemetry);
        robot.configureTeleOp(gamepad1, gamepad2);
    }

    /** Runs during INIT. */
    @Override
    public void initialize_loop() {
        Limelight.chooseAlliance(gamepad1, telemetry);
        telemetry.addLine("Point the INTAKE AWAY FROM THE DRIVER before START: that becomes forward");
        telemetry.update();
    }

    /**
     * Runs once at START: forward = where the intake points right now. Needed every time: the Pinpoint keeps its heading
     * between OpModes (Pedro only recalibrates it at INIT), so without this, forward is an angle left from the last run.
     */
    @Override
    public void preRun() {
        robot.drivetrain.resetHeading();
    }

    @Override
    public void run() {
        // Also while driving, in case it was forgotten during INIT
        Limelight.chooseAlliance(gamepad1, telemetry);
        // Runs the command scheduler, which calls every subsystem's periodic() (that's where
        // telemetry lines are added and the Pedro follower is updated)
        super.run();
        telemetry.update();
    }
}
