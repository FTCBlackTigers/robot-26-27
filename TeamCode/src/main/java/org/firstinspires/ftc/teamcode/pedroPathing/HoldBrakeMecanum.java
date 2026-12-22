package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

/**
 * Pedro's Mecanum, but with BRAKE while holding the end of a path. Pedro uses FLOAT there, so the robot rolls freely
 * whenever the hold power is near 0.
 * <p>
 * Paths themselves must stay FLOAT: the Foresight Tuner measured its braking numbers that way, so BRAKE while
 * following would need a full re-tune.
 * <p>
 * Autos also go through {@link WallGuard}, which keeps the robot from driving into walls.
 */
public class HoldBrakeMecanum extends Mecanum {
    private final WallGuard guard = new WallGuard();
    private Follower follower;

    public HoldBrakeMecanum(HardwareMap hardwareMap, MecanumConfig config) {
        super(hardwareMap, config);
    }

    /** Separate from the constructor because the Follower needs the drivetrain first. */
    public void setFollower(Follower follower) {
        this.follower = follower;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        if (manual) {
            super.drive(powers, true);
            return;
        }
        boolean wasStopped = guard.stopped();
        powers = guard.limit(powers, follower.pose(), follower.velocity(), follower.following(), System.nanoTime() / 1e9);
        if (guard.stopped() && !wasStopped) {
            RobotLog.addGlobalWarningMessage("Auto stopped driving: motors on but the robot wasn't moving. Against a wall, "
                    + "wrong start position, or Pinpoint problem (run Odometry Check).");
        }
        if (guard.stopped() || follower.holding()) {
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            applyDrive(powers);
        } else {
            super.drive(powers, false);
        }
    }
}
