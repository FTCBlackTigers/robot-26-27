package org.firstinspires.ftc.teamcode.commands.drive;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.Subsystem;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;

import java.util.function.DoubleConsumer;

/**
 * Turns toward the Limelight target until it's centered, and keeps it centered while the button is
 * held. With no target in view it stops and waits. Aims at the middle of our alliance's
 * hive face ({@link Limelight#getAimTx()}), so its four tags count as one target.
 * <p>
 * Right now the whole robot turns. Later a turret can use the exact same aiming math: give it the
 * turret instead of the drivetrain, e.g. {@code new AimAtTarget(limelight, turret::setPower, turret)}.
 * The turn power passed in is -1..1, + = counterclockwise (seen from above).
 * <p>
 * Tuning (on the robot, with Limelight Test open to see tx):
 * <ul>
 *     <li>Turns the wrong way and spins away: the sign is flipped, change {@code -tx} to {@code tx}.</li>
 *     <li>Too slow / stops short of center: raise {@link #MIN_POWER}, then {@link #KP}.</li>
 *     <li>Overshoots and wiggles around the target: lower {@link #KP}.</li>
 * </ul>
 */
public class AimAtTarget extends CommandBase {
    public static double KP = 0.02;           // turn power per degree of tx
    public static double MIN_POWER = 0.08;    // smallest power that still actually turns the robot
    public static double MAX_POWER = 1.0;     // safety cap
    public static double TOLERANCE_DEG = 1.0; // closer than this counts as aimed

    // Close to the target KP gives too little power to turn a heavy robot, so it would stop a few degrees short.
    // The longer it stays off target, the more is added. Overshoots near the target: lower BOOST_PER_SECOND.
    public static double BOOST_PER_SECOND = 0.15;
    public static double MAX_BOOST = 0.2;
    public static double BOOST_ZONE_DEG = 10; // farther than this KP is strong enough

    private final ElapsedTime loopTimer = new ElapsedTime();
    private double boost = 0;
    private double lastTx = 0;
    private final Limelight limelight;
    private final DoubleConsumer turn;

    /** Aim by turning the whole robot. */
    public AimAtTarget(Drivetrain drivetrain, Limelight limelight) {
        this(limelight, power -> drivetrain.driveRobotCentric(0, 0, power), drivetrain);
    }

    /** Aim by turning the whole robot, while the driver's left stick keeps driving it. */
    public AimAtTarget(Drivetrain drivetrain, Limelight limelight, GamepadEx driver) {
        this(limelight, power -> drivetrain.driveWhileAiming(driver.getLeftY(), -driver.getLeftX(), power), drivetrain);
    }

    /** Aim with anything that rotates (drivetrain now, turret later). */
    public AimAtTarget(Limelight limelight, DoubleConsumer turn, Subsystem rotator) {
        this.limelight = limelight;
        this.turn = turn;
        // Only the rotating part is required: the Limelight is just read
        addRequirements(rotator);
    }

    @Override
    public void initialize() {
        boost = 0;
        lastTx = 0;
        loopTimer.reset();
    }

    @Override
    public void execute() {
        double tx = limelight.getAimTx();
        double power = turnPowerFor(tx, limelight.hasGoal());
        double dt = Math.min(loopTimer.seconds(), 0.1); // a slow loop must not make one big step
        loopTimer.reset();

        boost = nextBoost(boost, tx, lastTx, power != 0, dt);
        lastTx = tx;
        turn.accept(power == 0 ? 0 : Math.copySign(Math.min(MAX_POWER, Math.abs(power) + boost), power));
    }

    /** Extra power for the next loop. Starts over when aimed, when the target is lost, and after swinging past it. */
    static double nextBoost(double boost, double tx, double lastTx, boolean turning, double dt) {
        if (!turning || tx * lastTx < 0 || Math.abs(tx) > BOOST_ZONE_DEG) return 0;
        return Math.min(MAX_BOOST, boost + BOOST_PER_SECOND * dt);
    }

    /**
     * Turn power (-1..1) for a target at {@code tx} degrees. 0 when there is no target or it's
     * already centered within {@link #TOLERANCE_DEG}. Pure math, no hardware, so it can be unit tested.
     */
    public static double turnPowerFor(double tx, boolean hasTarget) {
        if (!hasTarget || Math.abs(tx) < TOLERANCE_DEG) {
            return 0;
        }

        // tx is + when the target is to the right, and turning right is clockwise (negative)
        double power = -tx * KP;
        // A minimum power so small errors still move it, a cap so it never whips around
        double magnitude = Math.min(MAX_POWER, Math.max(MIN_POWER, Math.abs(power)));
        return Math.copySign(magnitude, power);
    }

    /** True when the target is in view and centered within {@link #TOLERANCE_DEG}. */
    public boolean isAimed() {
        return limelight.hasGoal() && Math.abs(limelight.getAimTx()) < TOLERANCE_DEG;
    }

    // Never finishes by itself, so holding the button keeps the target centered.
    // In an auto, end it with e.g. .withTimeout(1500)

    @Override
    public void end(boolean interrupted) {
        turn.accept(0);
    }
    @Override
    public boolean isFinished() {
    return false;
    }
}
