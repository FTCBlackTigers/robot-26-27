package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.automations.AimAndShoot;
import org.firstinspires.ftc.teamcode.commands.automations.EjectAll;
import org.firstinspires.ftc.teamcode.commands.drive.AimAtTarget;
import org.firstinspires.ftc.teamcode.commands.drive.DriveWithController;
import org.firstinspires.ftc.teamcode.commands.drive.Shake;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeIn;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeOut;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeWithFlower;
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
    public static final double READY_TOLERANCE_RPM = 100;

    /**
     * Added to the distance RPM when the last ball seen was red / blue (bigger than yellow). Still a guess: 1000 until 2026-12-21, lowered
     * because a shot went too high (~40% more speed is about twice the range). To measure: at one
     * spot find the speed that works with operator B for yellow and for red / blue, and put the difference here.
     */
    public static double NECTAR_EXTRA_RPM = 300;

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

        // Registered subsystems get periodic() called every loop, and their telemetry shows in this order. Shooter and goal first:
        // with warnings on the Driver Station, only the first few lines fit on the screen
        CommandScheduler.getInstance().registerSubsystem(shooter, limelight, drivetrain, intake, funnel, flower, colorSensor);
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

    /** Our goal is in view and the robot points roughly at it. */
    public boolean isAimed() {
        return limelight.hasGoal() && Math.abs(limelight.getAimTx()) < SPOT_AIM_DEG;
    }

    /**
     * gamepad1 (driver): sticks = drive (stick up = toward the intake, whichever way the robot faces),
     *                    LB hold = intake, RB hold = outtake
     *                    (driving keeps working), RT hold = turn to face the Limelight target (left stick keeps driving),
     *                    LT hold = shake: small moves right, left, forward, back (balls stuck while the ramp is in the flower).
     * gamepad2 (operator): A hold = shooter (speed from Limelight distance), B hold = shooter (manual speed),
     *                      dpad up/down = manual shooter RPM +/-100 (shown on telemetry),
     *                      dpad left hold = funnel in (to the shooter), dpad right hold = funnel out, Y press = flower arm down/up (down = the intake runs by itself, except while shooting),
     *                      RB / LB press = flower arm a bit higher / lower, only while it is down,
     *                      X press = one-button shot: aim, spin up, pause, feed. The left stick keeps driving (no feeding while moving).
     *                      Cancel: X again, or the driver's turn stick / RT / LT,
     *                      LT hold = eject: shooter and funnel in reverse, intake inward.
     * Rumble: gamepad1 two blips = good spot to shoot from, gamepad2 one buzz = flywheel at speed, feed now,
     *         gamepad2 one long = the one-button shot gave up (no goal in view, not aimed, or flywheel too slow),
     *         gamepad2 two blips = the driver's turn stick cancelled the shot,
     *         both four blips = wrong ball, the other alliance's color is at the sensor.
     */
    public void configureTeleOp(Gamepad gamepad1, Gamepad gamepad2) {
        GamepadEx driver = new GamepadEx(gamepad1);
        GamepadEx operator = new GamepadEx(gamepad2);

        // Driver
        drivetrain.setDefaultCommand(new DriveWithController(drivetrain, driver));
        // RT hold = turn to face the Limelight target. The left stick keeps driving, the turn stick pauses.
        new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > TRIGGER_THRESHOLD)
                .whileActiveOnce(new AimAtTarget(drivetrain, limelight, driver));
        new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > TRIGGER_THRESHOLD)
                .whileActiveOnce(new Shake(drivetrain));

        intake.setDefaultCommand(new IntakeWithFlower(intake, flower, shooter));
        // Driver intake: LB pulls in, that is how the drivers use it (Kobi, 2026-12-27). Intake commands only need the intake, so driving keeps working while held.
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenHeld(new IntakeOut(intake));
        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenHeld(new IntakeIn(intake));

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
        // yWasPressed: the SDK remembers the press. A GamepadEx button is only looked at once per loop, so a quick tap could be missed
        new Trigger(gamepad2::yWasPressed)
                .whenActive(new InstantCommand(flower::toggle, flower));
        operator.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(new InstantCommand(() -> flower.adjustDown(-0.01)));
        operator.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenPressed(new InstantCommand(() -> flower.adjustDown(0.01)));

        // One press runs the whole shot. The driver can always drive away, and gets everything back by touching the turn stick
        operator.getGamepadButton(GamepadKeys.Button.X)
                .toggleWhenPressed(AimAndShoot.forTeleOp(this, driver, () -> gamepad2.rumble(800), () -> gamepad2.rumbleBlips(2)));
        new Trigger(() -> operator.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > TRIGGER_THRESHOLD)
                .whileActiveOnce(new EjectAll(intake, funnel, shooter));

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
