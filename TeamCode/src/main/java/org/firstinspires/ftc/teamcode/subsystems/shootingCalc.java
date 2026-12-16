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
            // Back of the field is ~57-59 in. Rows measured before Shooter.KI (2026-12-16) don't count: the real speed was lower.
    };

    public double getRPM(double distance) {
        return getRPM(distance, TABLE);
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
