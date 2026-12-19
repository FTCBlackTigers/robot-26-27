package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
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
import org.firstinspires.ftc.teamcode.subsystems.ColorSensor;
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

    /** Pointing this close to the goal counts as aimed, for the rumble and the one-button shot. */
    private static final double SPOT_AIM_DEG = 5;
    private static final double READY_TOLERANCE_RPM = 100;
    /** The one-button shot waits for this; if it can't get there before its timeout, SPOT_AIM_DEG is good enough. */
    public static double SHOT_AIM_DEG = 2;

    /**
     * Added to the distance RPM when the last ball seen was red / blue (bigger than yellow). Kobi's pick (2026-12-19), not measured yet: at one
     * spot find the speed that works with operator B for yellow and for red / blue, and put the difference here.
     */
    public static double NECTAR_EXTRA_RPM = 1000;

    // One-button shot (operator X)
    public static long SHOT_SETTLE_MS = 200;         // the pause: must still be ready after this, then it feeds
    public static long SHOT_READY_TIMEOUT_MS = 4000; // not ready by then = give up without feeding
    public static long SHOT_FEED_MS = 1000;          // how long the funnel runs. Raise it if balls are left inside

    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Shooter shooter;
    public final shootingCalc shootingCalc = new shootingCalc();
    public final Funnel funnel;
    public final Flower flower;
    public final ColorSensor colorSensor; // safe when missing: telemetry says so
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
        colorSensor = new ColorSensor(hardwareMap, telemetry);

        // Registered subsystems get periodic() called every loop
        CommandScheduler.getInstance().registerSubsystem(drivetrain, intake, shooter, funnel, flower, limelight, colorSensor);
    }

    /** Shooter on, with the speed from the Limelight distance, faster for a red / blue ball. A new command each time (a command can't be reused in groups). */
    public ShooterCommand shooterFromDistance() {
        return new ShooterCommand(shooter, () ->
                shootingCalc.getRPM(limelight.getDistanceFromTarget()) + (colorSensor.isNectar() ? NECTAR_EXTRA_RPM : 0));
    }

    /** Our goal is in view, the robot points at it, and shots work from this distance. */
    public boolean atShootingSpot() {
        return isAimed()
                && shootingCalc.inRange(limelight.getDistanceFromTarget());
    }

    private boolean isAimed() {
        return limelight.hasGoal() && Math.abs(limelight.getAimTx()) < SPOT_AIM_DEG;
    }

    private boolean readyToShoot() {
        return isAimed() && Math.abs(limelight.getAimTx()) < SHOT_AIM_DEG && !drivetrain.isMoving() && shooter.atSpeed(READY_TOLERANCE_RPM);
    }

    /**
     * The whole shot as one command: aim and spin up together, short pause, feed, stop everything.
     * Never feeds when the goal isn't in view or the robot isn't pointing at it: {@code onGiveUp} runs instead.
     */
    public Command aimAndShoot(Runnable onGiveUp) {
        return new SequentialCommandGroup(
                new SequentialCommandGroup(
                        // Checked twice: while swinging past the goal it can look ready for an instant
                        new WaitUntilCommand(this::readyToShoot),
                        new WaitCommand(SHOT_SETTLE_MS),
                        new WaitUntilCommand(this::readyToShoot)
                ).withTimeout(SHOT_READY_TIMEOUT_MS),
                new ConditionalCommand(
                        new Funnel_In(funnel).withTimeout(SHOT_FEED_MS),
                        new InstantCommand(onGiveUp),
                        // With a dead encoder atSpeed() is never true: by the timeout it has spun up anyway, so shoot
                        () -> isAimed() && (shooter.atSpeed(READY_TOLERANCE_RPM) || shooter.isEncoderBroken()))
        ).deadlineWith(new AimAtTarget(drivetrain, limelight), shooterFromDistance());
    }

    /**
     * gamepad1 (driver): sticks = drive (field-centric: stick up = away from the driver, whichever way the robot faces),
     *                    dpad up = reset heading (point the intake away from the driver first),
     *                    Y = switch field-centric / robot-centric, X / B = blue / red goal, RB hold = intake, LB hold = outtake
     *                    (driving keeps working), RT hold = turn to face the Limelight target (sticks pause while held).
     * gamepad2 (operator): RB hold = intake, LB hold = outtake, A hold = shooter (speed from Limelight distance), B hold = shooter (manual speed),
     *                      dpad up/down = manual shooter RPM +/-100 (shown on telemetry),
     *                      dpad left hold = funnel in (to the shooter), dpad right hold = funnel out, Y press = flower open/close,
     *                      X press = one-button shot: aim, spin up, pause, feed (driver sticks pause; X again or driver RT cancels).
     * Rumble: gamepad1 two blips = good spot to shoot from, gamepad2 one buzz = flywheel at speed, feed now,
     *         gamepad2 one long = the one-button shot gave up (no goal in view, not aimed, or flywheel too slow),
     *         both four blips = wrong ball, the other alliance's color is at the sensor.
     */
    public void configureTeleOp(Gamepad gamepad1, Gamepad gamepad2) {
        GamepadEx driver = new GamepadEx(gamepad1);
        GamepadEx operator = new GamepadEx(gamepad2);

        // Driver
        drivetrain.setDefaultCommand(new DriveWithController(drivetrain, driver));
        // Not OPTIONS: the SDK treats it as START, so START + A (connecting the gamepad) reset the heading at any angle
        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(new InstantCommand(drivetrain::resetHeading));
        driver.getGamepadButton(GamepadKeys.Button.Y)
                .whenPressed(new InstantCommand(drivetrain::toggleFieldCentric));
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

        // One press runs the whole shot. It turns the robot, so the driver's sticks pause until it ends.
        operator.getGamepadButton(GamepadKeys.Button.X)
                .toggleWhenPressed(aimAndShoot(() -> gamepad2.rumble(800)));

        // Rumble
        new Trigger(new Debounced(this::atShootingSpot, 300))
                .whenActive(new InstantCommand(() -> gamepad1.rumbleBlips(2)));
        new Trigger(colorSensor::seesOpponentBall)
                .whenActive(new InstantCommand(() -> {
                    gamepad1.rumbleBlips(4);
                    gamepad2.rumbleBlips(4);
                }));
        // Buzzes again after a ball slowed the flywheel down and it has recovered
        new Trigger(new Debounced(() -> shooter.atSpeed(READY_TOLERANCE_RPM), 150))
                .whenActive(new InstantCommand(() -> gamepad2.rumble(250)));
    }
}
