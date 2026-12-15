package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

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

    // For shootAtStop(): the flywheel keeps spinning between stops, so each stop is short
    public static double STOP_FEED_MS = 1000;       // how long the funnel feeds at each stop
    public static double STOPPED_SPEED = 2;         // inches/s: slower than this counts as stopped
    public static double STOPPED_TURN_RATE = Math.toRadians(10); // per second

    // Must stay still this long: an overshoot also has zero speed for an instant, when it turns back
    public static double STILL_MS = 200;

    private final ElapsedTime sinceSpinUp = new ElapsedTime();
    private final ElapsedTime sinceMoving = new ElapsedTime();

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

    /** Start the flywheel and leave it running. Put it first in an auto that uses {@link #shootAtStop}. */
    public Command spinUp() {
        return instant(() -> {
            shooter.spinUp();
            sinceSpinUp.reset();
        });
    }

    /**
     * Shoot at a stop between paths: wait until the robot stands still (Ivy's follow() ends while it's still
     * rolling) and the flywheel is at speed, feed for {@link #STOP_FEED_MS}, stop the funnel. The flywheel stays on.
     * Needs {@link #spinUp()} earlier. With a dead encoder atSpeed() is never true, so time since spin-up counts too.
     */
    public Command shootAtStop(Follower follower) {
        return sequential(
                instant(sinceMoving::reset),
                race(
                        waitUntil(() -> standingStill(follower)
                                && (shooter.atSpeed(AT_SPEED_TOLERANCE_RPM)
                                || sinceSpinUp.milliseconds() > SPIN_UP_TIMEOUT_MS)),
                        waitMs(SPIN_UP_TIMEOUT_MS)
                ),
                instant(funnel::transfer),
                waitMs(STOP_FEED_MS),
                instant(funnel::stop)
        );
    }

    private boolean standingStill(Follower follower) {
        if (follower.velocity().linSpeed() > STOPPED_SPEED
                || Math.abs(follower.velocity().omega) > STOPPED_TURN_RATE) {
            sinceMoving.reset();
        }
        return sinceMoving.milliseconds() > STILL_MS;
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
