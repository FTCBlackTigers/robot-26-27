package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Linear RPM-from-distance between two measured points. Fill in min/max (distance in meters from the
 * Limelight, velocity in RPM) after measuring. Returns NaN while uncalibrated or with no target, and
 * ShooterCommand then falls back to the manual speed.
 */
public class shootingCalc {
    ShootParams min = new ShootParams(0,0);
    ShootParams max = new ShootParams(0,0);

    public double getRPM(double distance) {

        if (distance < 0 || max.getDistance() == min.getDistance()) {
            return Double.NaN;
        }
        return min.getVelocity() + ((distance - min.getDistance()) / (max.getDistance() - min.getDistance())) * (max.getVelocity() - min.getVelocity());
    }
}
