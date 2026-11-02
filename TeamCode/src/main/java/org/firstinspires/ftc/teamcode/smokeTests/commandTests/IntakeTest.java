package org.firstinspires.ftc.teamcode.smokeTests.commandTests;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeIn;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeOut;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * Smallest useful robot for the intake: only the intake subsystem. Checks that the command system
 * and the intake button bindings work before the other subsystems are added back.
 */
public class IntakeTest {
    public final Intake intake;

    public IntakeTest(HardwareMap hardwareMap, Telemetry telemetry) {
        // Clear anything a previous OpMode left in the scheduler
        CommandScheduler.getInstance().reset();
        intake = new Intake(hardwareMap, telemetry);
        CommandScheduler.getInstance().registerSubsystem(intake);
    }

    /** gamepad1 only: RB hold = intake, LB hold = outtake. */
    public void configureTeleOp(Gamepad gamepad1) {
        GamepadEx driver = new GamepadEx(gamepad1);

        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenHeld(new IntakeIn(intake));
        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenHeld(new IntakeOut(intake));
    }
}
