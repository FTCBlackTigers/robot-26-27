package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Funnel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Shooter / intake / funnel steps for Pedro (Ivy) autos.
 * <p>
 * Why not just wrap the TeleOp commands: autos run Ivy's scheduler, not SolversLib's, so nobody calls the
 * subsystems' periodic() (the shooter's speed control lives there, without it the flywheel gets no power), and
 * the TeleOp hold-commands (ShooterCommand, IntakeIn) never finish, so a sequential() waits on them forever.
 * <p>
 * Use: create in runOpMode() (NOT as a field: hardwareMap is null until then), call {@link #periodic()} every
 * loop, and put {@link #shoot()}, {@link #intakeOn()}, ... in the sequential().
 */
public class AutoActions {
    public static double SPIN_UP_TIMEOUT_MS = 2000; // shoot anyway if not at speed by then
    public static double AT_SPEED_TOLERANCE_RPM = 150;
    public static double FEED_MS = 2500;            // how long the funnel feeds balls into the shooter

    public final Shooter shooter;
    public final Intake intake;
    public final Funnel funnel;

    public AutoActions(HardwareMap hardwareMap, Telemetry telemetry) {
        shooter = new Shooter(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry);
        funnel = new Funnel(hardwareMap, telemetry);
    }

    /** Call every loop: runs the shooter speed control and adds telemetry. */
    public void periodic() {
        shooter.periodic();
        intake.periodic();
        funnel.periodic();
    }

    /** Spin up, wait until at speed (max {@link #SPIN_UP_TIMEOUT_MS}), feed for {@link #FEED_MS}, stop shooter + funnel. */
    public Command shoot() {
        return sequential(
                instant(shooter::spinUp),
                race(waitUntil(() -> shooter.atSpeed(AT_SPEED_TOLERANCE_RPM)), waitMs(SPIN_UP_TIMEOUT_MS)),
                instant(funnel::transfer),
                waitMs(FEED_MS),
                instant(() -> {
                    funnel.stop();
                    shooter.stop();
                })
        );
    }

    public Command intakeOn() {
        return instant(intake::intake);
    }

    public Command intakeOff() {
        return instant(intake::stop);
    }

    /** Everything off. Also call at the end of runOpMode. */
    public void stopAll() {
        shooter.stop();
        intake.stop();
        funnel.stop();
    }
}
