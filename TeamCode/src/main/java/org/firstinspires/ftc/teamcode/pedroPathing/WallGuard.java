package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

/**
 * Last safety check on Pedro's drive power in autos (never TeleOp driving). Two independent rules:
 * <ul>
 * <li>Close to a wall, remove the part of the power that pushes toward it. Only as good as the position.</li>
 * <li>Power on but not moving for {@link #STUCK_SECONDS}: stop driving until that path is given up. Only
 * {@code driveInto} gives a path up, so any other auto stays stopped until the next INIT. This one works with a wrong
 * position too: robot placed wrong, or the Pinpoint unplugged / not answering.</li>
 * </ul>
 */
class WallGuard {
    static final double FIELD_SIZE = 144;
    /** Center to edge, inches: with the intake touching the wall the center is 8 in from it. */
    static final double ROBOT_HALF_SIZE = 8;
    /** The robot rolls on for about speed x this after the power is gone. */
    static final double STOPPING_SECONDS = 0.15;

    static final double STUCK_SECONDS = 0.7;
    static final double STUCK_POWER = 0.25;
    static final double STUCK_SPEED = 2;       // inches/s
    static final double STUCK_TURN_SPEED = 0.2; // radians/s

    private double stuckSince = Double.NaN;
    private boolean stopped = false;

    boolean stopped() {
        return stopped;
    }

    /** @param following true on a path, false while holding its end (pushing without moving is normal there) */
    DrivePowers limit(DrivePowers powers, Pose pose, Velocity velocity, boolean following, double seconds) {
        if (!following) stopped = false; // the path was given up: the next one may try, e.g. back away from the flower
        if (stopped) return DrivePowers.zero();
        powers = awayFromWalls(powers, pose, velocity);

        double power = Math.max(Math.hypot(powers.forward(), powers.strafe()), Math.abs(powers.turn()));
        // Written as "not moving" so that a NaN speed counts as stuck
        boolean moving = Math.hypot(velocity.vx, velocity.vy) > STUCK_SPEED || Math.abs(velocity.omega) > STUCK_TURN_SPEED;
        if (!following || moving || power < STUCK_POWER) {
            stuckSince = Double.NaN;
        } else if (Double.isNaN(stuckSince)) {
            stuckSince = seconds;
        } else if (seconds - stuckSince > STUCK_SECONDS) {
            stopped = true;
            return DrivePowers.zero();
        }
        return powers;
    }

    private static DrivePowers awayFromWalls(DrivePowers powers, Pose pose, Velocity velocity) {
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        double reach = ROBOT_HALF_SIZE * (Math.abs(cos) + Math.abs(sin)); // a turned robot's corners stick out
        // Robot directions -> field directions, so x and y can be checked separately
        double x = powers.forward() * cos - powers.strafe() * sin;
        double y = powers.forward() * sin + powers.strafe() * cos;
        double safeX = awayFromWalls(x, pose.x() + velocity.vx * STOPPING_SECONDS, reach);
        double safeY = awayFromWalls(y, pose.y() + velocity.vy * STOPPING_SECONDS, reach);
        if (safeX == x && safeY == y) return powers;
        return new DrivePowers(safeX * cos + safeY * sin, safeY * cos - safeX * sin, powers.turn());
    }

    private static double awayFromWalls(double power, double position, double reach) {
        if (position < reach) return Math.max(0, power);
        if (position > FIELD_SIZE - reach) return Math.min(0, power);
        return power;
    }
}
