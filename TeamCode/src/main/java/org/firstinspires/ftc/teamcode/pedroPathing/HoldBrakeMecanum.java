package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.BooleanSupplier;

/**
 * Pedro's Mecanum, but with BRAKE while holding the end of a path. Pedro uses FLOAT there, so the robot rolls freely
 * whenever the hold power is near 0.
 * <p>
 * Paths themselves must stay FLOAT: the Foresight Tuner measured its braking numbers that way, so BRAKE while
 * following would need a full re-tune.
 */
public class HoldBrakeMecanum extends Mecanum {
    private BooleanSupplier holding = () -> false;

    public HoldBrakeMecanum(HardwareMap hardwareMap, MecanumConfig config) {
        super(hardwareMap, config);
    }

    /** Pass {@code follower::holding}. Separate from the constructor because the Follower needs the drivetrain first. */
    public void brakeWhile(BooleanSupplier holding) {
        this.holding = holding;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        if (!manual && holding.getAsBoolean()) {
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            applyDrive(powers);
        } else {
            super.drive(powers, manual);
        }
    }
}
