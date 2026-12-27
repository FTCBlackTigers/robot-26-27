package org.firstinspires.ftc.teamcode.commands.drive;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

/**
 * Shakes the robot while the button is held: small moves right, left, forward, back, again and again. For balls that
 * are stuck while the ramp is in the flower. The sticks pause while it runs. The moves are relative to the robot
 * (forward = toward the intake) and timed, so the robot ends up about where it started, not exactly.
 */
public class Shake extends CommandBase {
    public static double POWER = 0.6;   // times the driving speed multiplier (0.7). Raise if it doesn't move, lower if too wild
    public static double STEP_MS = 120; // how long each small move takes: longer = bigger moves

    private static final double[][] MOVES = {{0, -1}, {0, 1}, {1, 0}, {-1, 0}}; // {forward, left}

    // For autos at the flower. Back first, and longer forward than back: the flower stops it in front, so it can't creep away from it
    public static double BACK_MS = 130, FORWARD_MS = 180;

    private final boolean onlyForwardBack;
    private final Drivetrain drivetrain;
    private final ElapsedTime timer = new ElapsedTime();

    public Shake(Drivetrain drivetrain) {
        this(drivetrain, false);
    }

    /** Back and forward only, starting against the flower. Runs until stopped: add withTimeout. */
    public static Shake backAndForward(Drivetrain drivetrain) {
        return new Shake(drivetrain, true);
    }

    private Shake(Drivetrain drivetrain, boolean onlyForwardBack) {
        this.onlyForwardBack = onlyForwardBack;
        this.drivetrain = drivetrain;
        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        timer.reset();
    }

    @Override
    public void execute() {
        double ms = timer.milliseconds();
        double[] move = onlyForwardBack ? new double[]{forwardAt(ms), 0} : moveAt(ms);
        drivetrain.driveRobotCentric(move[0] * POWER, move[1] * POWER, 0);
    }

    /** {forward, left} this long after the start. */
    static double[] moveAt(double ms) {
        return MOVES[(int) (ms / STEP_MS) % MOVES.length];
    }

    /** -1 = back, 1 = forward. */
    static double forwardAt(double ms) {
        return ms % (BACK_MS + FORWARD_MS) < BACK_MS ? -1 : 1;
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.stop();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
