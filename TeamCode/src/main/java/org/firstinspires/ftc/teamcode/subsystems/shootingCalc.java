package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Shooter RPM from the distance to the goal, blended between measured rows.
 * <p>
 * Filling {@link #TABLE} (on the field, Main TeleOp, charged battery):
 * <ol>
 *     <li>Park at a distance and hold driver RT so the robot faces the goal.</li>
 *     <li>Hold operator B (manual speed) and tune with dpad up/down until shots go in.</li>
 *     <li>Write down "Goal distance" and "Shooter manual RPM" from telemetry as one row.</li>
 *     <li>Repeat for 4-5 distances, from the closest to the farthest you shoot from.</li>
 * </ol>
 * With fewer than 2 rows, or no distance, it returns NaN and ShooterCommand uses the manual speed.
 */
public class shootingCalc {
    /** {distance in inches, RPM}, closest first. Needs at least 2 rows to be used. */
    public static final ShootParams[] TABLE = {
            // new ShootParams(distance, rpm),
            // 2026-12-16, red goal, near basket up. From 44 in nothing went in at any speed: too steep for the fixed angle.
            // 2026-12-21, not yet shot. 47 = 2320, 53 = 2340, 55 = 2370, 59 = 2420, 65 = 2450 made 3 perfect shots from an unknown
            // spot (not the back), then missed from another spot and from fully back. So: slower far away, around the measured 59 in row.
            // Measured 12-16/18 in steps of 100: 47 = 2300, 53 = 2200, 55 = 2200, 59 = 2300, 65 = 2200.
            // 2026-12-23: those 2300-2320 were too strong (drivers), so 100 less, about the measured speeds. Not yet shot. FeedAtSpeed
            // also came in then: every ball now leaves at full speed, not only the first.
            new ShootParams(47, 2220),
            new ShootParams(53, 2200),
            new ShootParams(55, 2200),
            new ShootParams(59, 2200),
            new ShootParams(65, 2220),
    };

    private static final double RANGE_MARGIN_IN = 2;

    public double getRPM(double distance) {
        return getRPM(distance, TABLE);
    }

    /** True at a distance we measured shots for, so it's worth shooting from here. */
    public boolean inRange(double distance) {
        return inRange(distance, TABLE);
    }

    static boolean inRange(double distance, ShootParams[] table) {
        return table.length >= 2
                && distance >= table[0].getDistance() - RANGE_MARGIN_IN
                && distance <= table[table.length - 1].getDistance() + RANGE_MARGIN_IN;
    }

    /** Pure math, so it can be unit tested. Past either end it keeps that end's RPM instead of guessing. */
    static double getRPM(double distance, ShootParams[] table) {
        if (!(distance > 0) || table.length < 2) return Double.NaN;
        if (distance <= table[0].getDistance()) return table[0].getVelocity();

        for (int i = 1; i < table.length; i++) {
            ShootParams near = table[i - 1], far = table[i];
            if (distance <= far.getDistance()) {
                double t = (distance - near.getDistance()) / (far.getDistance() - near.getDistance());
                return near.getVelocity() + t * (far.getVelocity() - near.getVelocity());
            }
        }
        return table[table.length - 1].getVelocity();
    }
}
