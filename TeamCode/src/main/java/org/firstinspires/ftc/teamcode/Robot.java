package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.drive.AimAtTarget;
import org.firstinspires.ftc.teamcode.commands.drive.DriveWithController;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeIn;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeOut;
import org.firstinspires.ftc.teamcode.commands.intake.Funnel_In;
import org.firstinspires.ftc.teamcode.commands.intake.Funnel_Out;
import org.firstinspires.ftc.teamcode.commands.shooter.ManualShootingCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.ShooterCommand;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Funnel;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.shootingCalc;
import org.firstinspires.ftc.teamcode.util.Debounced;

/**
 * The whole robot: creates every subsystem once and holds the TeleOp button bindings.
 * Every OpMode (TeleOp and Autonomous) builds one of these.
 */
public class Robot {
    /** How far a trigger must be pressed (0-1) to count. */
    private static final double TRIGGER_THRESHOLD = 0.3;

    /** Pointing this close to the goal counts as aimed, for the rumble. */
    private static final double SPOT_AIM_DEG = 5;
    private static final double READY_TOLERANCE_RPM = 100;

    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Shooter shooter;
    public final shootingCalc shootingCalc = new shootingCalc();
    public final Funnel funnel;
    public final Flower flower;
    public final Limelight limelight; // safe without a camera: just reports "not connected"

    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        // Clear anything a previous OpMode left in the scheduler
        CommandScheduler.getInstance().reset();

        drivetrain = new Drivetrain(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry);
        shooter = new Shooter(hardwareMap, telemetry);
        limelight = new Limelight(hardwareMap, telemetry);
        funnel = new Funnel(hardwareMap, telemetry);
        flower = new Flower(hardwareMap, telemetry);

        // Registered subsystems get periodic() called every loop
        CommandScheduler.getInstance().registerSubsystem(drivetrain, intake, shooter, funnel, flower, limelight);
    }

    /** Shooter on, with the speed from the Limelight distance. A new command each time (a command can't be reused in groups). */
    public ShooterCommand shooterFromDistance() {
        return new ShooterCommand(shooter, () -> shootingCalc.getRPM(limelight.getDistanceFromTarget()));
    }

    /** Our goal is in view, the robot points at it, and shots work from this distance. */
    public boolean atShootingSpot() {
        return limelight.hasGoal()
                && Math.abs(limelight.getAimTx()) < SPOT_AIM_DEG
                && shootingCalc.inRange(limelight.getDistanceFromTarget());
    }

    /**
     * gamepad1 (driver): sticks = drive, OPTIONS = reset heading, X / B = blue / red goal, RB hold = intake, LB hold = outtake
     *                    (driving keeps working), RT hold = turn to face the Limelight target (sticks pause while held).
     * gamepad2 (operator): RB hold = intake, LB hold = outtake, A hold = shooter (speed from Limelight distance), B hold = shooter (manual speed),
     *                      dpad up/down = manual shooter RPM +/-100 (shown on telemetry),
     *                      dpad left hold = funnel in (to the shooter), dpad right hold = funnel out, Y press = flower open/close.
     * Rumble: gamepad1 two blips = good spot to shoot from, gamepad2 one buzz = flywheel at speed, feed now.
     */
    public void configureTeleOp(Gamepad gamepad1, Gamepad gamepad2) {
        GamepadEx driver = new GamepadEx(gamepad1);
        GamepadEx operator = new GamepadEx(gamepad2);

        // Driver
        drivetrain.setDefaultCommand(new DriveWithController(drivetrain, driver));
        driver.getGamepadButton(GamepadKeys.Button.OPTIONS)
                .whenPressed(new InstantCommand(drivetrain::resetHeading));
        // RT hold = turn to face the Limelight target. It takes over the drivetrain, so the sticks pause
        // while it's held. Keep it off any button that's also used while driving.
        new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > TRIGGER_THRESHOLD)
                .whileActiveOnce(new AimAtTarget(drivetrain, limelight));

        // Driver intake. Intake commands only need the intake, so driving keeps working while held.
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenHeld(new IntakeIn(intake));
        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenHeld(new IntakeOut(intake));

        // Operator (bumpers still run the intake too, as a backup)
        operator.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenHeld(new IntakeIn(intake));
        operator.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenHeld(new IntakeOut(intake));
        operator.getGamepadButton(GamepadKeys.Button.A)
                .whenHeld(shooterFromDistance());
        operator.getGamepadButton(GamepadKeys.Button.B)
                .whenHeld(new ManualShootingCommand(shooter));
        operator.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(new InstantCommand(() -> shooter.adjustRpm(Shooter.RPM_STEP)));
        operator.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(new InstantCommand(() -> shooter.adjustRpm(-Shooter.RPM_STEP)));
        operator.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenHeld(new Funnel_In(funnel));
        operator.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenHeld(new Funnel_Out(funnel));
        operator.getGamepadButton(GamepadKeys.Button.Y)
                .whenPressed(new InstantCommand(flower::toggle, flower));

        // Rumble
        new Trigger(new Debounced(this::atShootingSpot, 300))
                .whenActive(new InstantCommand(() -> gamepad1.rumbleBlips(2)));
        // Buzzes again after a ball slowed the flywheel down and it has recovered
        new Trigger(new Debounced(() -> shooter.atSpeed(READY_TOLERANCE_RPM), 150))
                .whenActive(new InstantCommand(() -> gamepad2.rumble(250)));
    }
}
