
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.commands.drive.AimAtTarget;
import org.firstinspires.ftc.teamcode.commands.drive.DriveWithController;
import org.firstinspires.ftc.teamcode.commands.intake.Funnel_Out;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeIn;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeOut;
import org.firstinspires.ftc.teamcode.commands.intake.Funnel_In;
import org.firstinspires.ftc.teamcode.commands.shooter.ShooterCommand;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Funnel;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

public class Robot {

    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Funnel funnel;
    public final Shooter shooter;
    public final Limelight limelight;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {

        // Reset scheduler
        CommandScheduler.getInstance().reset();

        // Initialize subsystems
        drivetrain = new Drivetrain(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry);

        funnel = new Funnel(hardwareMap, telemetry);

        shooter = new Shooter(hardwareMap, telemetry);
        limelight = new Limelight(hardwareMap, telemetry);

        // Register subsystems
        CommandScheduler.getInstance().registerSubsystem(
                drivetrain, intake, funnel, shooter, limelight
        );
    }

    public void configureTeleOp(Gamepad gamepad1, Gamepad gamepad2) {

        GamepadEx driver = new GamepadEx(gamepad1);
        GamepadEx operator = new GamepadEx(gamepad2);

        // Driver
        drivetrain.setDefaultCommand(
                new DriveWithController(drivetrain, driver)
        );

        driver.getGamepadButton(GamepadKeys.Button.OPTIONS)
                .whenPressed(new InstantCommand(drivetrain::resetHeading));

        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenHeld(new AimAtTarget(drivetrain, limelight));

        // Operator
        operator.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenHeld(new IntakeIn(intake));

        operator.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenHeld(new IntakeOut(intake));

        operator.getGamepadButton(GamepadKeys.Button.A)
                .whenHeld(new ShooterCommand(shooter));

        // Funnel - In
        operator.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenHeld(new Funnel_In(funnel));

        //Funnel - Out
        operator.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenHeld(new Funnel_Out(funnel));

    }
}
