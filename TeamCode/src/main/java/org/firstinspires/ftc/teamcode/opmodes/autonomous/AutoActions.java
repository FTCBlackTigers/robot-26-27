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
import org.firstinspires.ftc.teamcode.commands.shooter.ShooterCommand;
import org.firstinspires.ftc.teamcode.subsystems.Funnel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shootingCalc;

/**
 * Shooter / intake / funnel steps for Pedro (Ivy) autos.
 * <p>
 * Why not just wrap the TeleOp commands: autos run Ivy's scheduler, not SolversLib's, so nobody calls the
 * subsystems' periodic() (the shooter's speed control lives there, without it the flywheel gets no power), and
 * the TeleOp hold-commands (ShooterCommand, IntakeIn) never finish, so a sequential() waits on them forever.
 * <p>
 * Adding it to a Pedro visualizer export (AutoPath2 is a finished example):
 * <ol>
 *     <li>Field: {@code private AutoActions actions;} (don't create it here: hardwareMap is null until runOpMode)</li>
 *     <li>In runOpMode(), after createFollower: {@code actions = new AutoActions(hardwareMap, telemetry);}</li>
 *     <li>In the while loop, after Scheduler.execute(): {@code actions.periodic();}</li>
 *     <li>After the while loop: {@code actions.stopAll();}</li>
 *     <li>In autoRoutine(), put steps between the paths:
 * <pre>
 * return sequential(
 *         actions.spinUp(),                  // once, at the start
 *         follow(follower, path1()),
 *         actions.shootAtStop(follower),     // speed from the Limelight distance
 *         actions.intakeOn(),
 *         follow(follower, path2()),         // collects while driving
 *         actions.intakeOff(),
 *         follow(follower, path3()),
 *         actions.shootAtStop(follower, 2600) // fixed RPM, for a spot where the camera can't see the tag
 * );
 * </pre></li>
 * </ol>
 * Shooting speed: the Limelight distance through {@link shootingCalc#TABLE}, the same as operator A in TeleOp.
 * With no tag in view it keeps the last speed, and before the first tag it uses Shooter.TARGET_RPM. The robot has to
 * face the goal at the stop: that's the path's end heading.
 * <p>
 * TeleOp commands also work with a time limit, e.g.
 * {@code IvyCommandAdapter.fromSolversLib(new IntakeOut(actions.intake)).timeout(1)} (seconds).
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

    // Same speed logic as operator A. Run by hand here, only while speedFromDistance is true
    private final ShooterCommand distanceSpeed;
    private boolean speedFromDistance = false;

    public final Shooter shooter;
    public final Intake intake;
    public final Funnel funnel;
    public final Limelight limelight; // safe without a camera: the speed is then Shooter.TARGET_RPM

    public AutoActions(HardwareMap hardwareMap, Telemetry telemetry) {
        shooter = new Shooter(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry);
        funnel = new Funnel(hardwareMap, telemetry);
        limelight = new Limelight(hardwareMap, telemetry);

        shootingCalc calc = new shootingCalc();
        distanceSpeed = new ShooterCommand(shooter, () -> calc.getRPM(limelight.getDistanceFromTarget()));
    }

    /** Call every loop: picks the shooter speed, runs its speed control and adds telemetry. */
    public void periodic() {
        limelight.periodic();
        if (speedFromDistance) distanceSpeed.execute();
        shooter.periodic();
        intake.periodic();
        funnel.periodic();
    }

    private void startFlywheel() {
        distanceSpeed.initialize();
        distanceSpeed.execute();
        speedFromDistance = true;
        sinceSpinUp.reset();
    }

    private void stopFlywheel() {
        speedFromDistance = false;
        shooter.stop();
    }

    /** Spin up, wait until at speed (max {@link #SPIN_UP_TIMEOUT_MS}), feed for {@link #FEED_MS}, stop shooter + funnel. */
    public Command shoot() {
        return sequential(
                instant(this::startFlywheel),
                race(waitUntil(() -> shooter.atSpeed(AT_SPEED_TOLERANCE_RPM)), waitMs(SPIN_UP_TIMEOUT_MS)),
                instant(funnel::transfer),
                waitMs(FEED_MS),
                instant(() -> {
                    funnel.stop();
                    stopFlywheel();
                })
        );
    }

    /** Start the flywheel and leave it running. Put it first in an auto that uses {@link #shootAtStop}. */
    public Command spinUp() {
        return instant(this::startFlywheel);
    }

    /**
     * Shoot at a stop between paths: wait until the robot stands still (Ivy's follow() ends while it's still
     * rolling) and the flywheel is at speed, feed for {@link #STOP_FEED_MS}, stop the funnel. The flywheel stays on.
     * The speed comes from the Limelight distance. Without {@link #spinUp()} earlier it still works, but this stop
     * also waits for the flywheel to start.
     */
    public Command shootAtStop(Follower follower) {
        return sequential(instant(() -> {
            if (shooter.getTargetRpm() == 0) startFlywheel(); // off: an auto without spinUp()
            speedFromDistance = true;
        }), waitAndFeed(follower));
    }

    /** Same, but at a fixed speed, for a stop where the camera can't see the tag. The next plain one uses the camera again. */
    public Command shootAtStop(Follower follower, double rpm) {
        return sequential(
                instant(() -> {
                    if (shooter.getTargetRpm() == 0) startFlywheel();
                    speedFromDistance = false;
                    shooter.setTargetRpm(rpm, "fixed");
                }),
                waitAndFeed(follower));
    }

    private Command waitAndFeed(Follower follower) {
        return sequential(
                instant(sinceMoving::reset),
                race(
                        // With a dead encoder atSpeed() is never true, so time since spin-up counts instead.
                        // Only then: the speed changes between stops, so it has to be checked at each one
                        waitUntil(() -> standingStill(follower)
                                && (shooter.atSpeed(AT_SPEED_TOLERANCE_RPM)
                                || (shooter.isEncoderBroken() && sinceSpinUp.milliseconds() > SPIN_UP_TIMEOUT_MS))),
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

    /** Spits balls out. {@link #intakeOff()} stops it. */
    public Command intakeOut() {
        return instant(intake::outtake);
    }

    public Command intakeOff() {
        return instant(intake::stop);
    }

    /** Everything off. Also call at the end of runOpMode. */
    public void stopAll() {
        stopFlywheel();
        intake.stop();
        funnel.stop();
    }
}
