package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing 3.0 constants, tuned on this robot (see the dated comments below). To re-tune, run the
 * AutoTune procedures in {@link Tuning} (see https://pedropathing.com/docs/pathing/tuning) and paste the
 * generated configs here.
 * If you use a different drivetrain or localizer, swap the config classes and {@link #createFollower} to match.
 */
public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        // Must match the Driver Station configuration exactly (case-sensitive)
        c.frontLeftName.set("LF");
        c.frontRightName.set("RF");
        c.backLeftName.set("LB");
        c.backRightName.set("RB");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

        c.powerThreshold.set(0.01);
        c.manualBrakeMode.set(true); // TeleOp: BRAKE when the sticks are released (paths always FLOAT, Pedro holds the end pose itself)
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        // Swingarm pods (48 mm wheel). Until 2026-12-15 this said 4_BAR (32 mm), so every distance read 2/3 of the real
        // one and autos drove 1.5x too far. If distances are ever off by 1.5x again, check this line first.
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        // The offsets are the 2026-12-14 numbers below x1.5 (they were measured as 4_BAR). Check them with a tape measure.
        // Pinpoint Tuner 2026-12-14 gave 4.138 / +4.007 with yPodDirection FORWARD, but Odometry Check (push left ->
        // y must go up) says the Y pod is REVERSED, and the Hold Test only returns to place with REVERSED. The tuner
        // measures the offsets with the direction it detected, so a backwards Y pod flips the sign of yPodOffset:
        // hence the minus here. The Y pod really is behind center (photo 2026-12-15), so minus is right.
        // xPodOffset = how far LEFT of center the X (forward) pod is, yPodOffset = how far FORWARD the Y pod is.
        c.xPodOffset.set(6.207319544994926);
        c.yPodOffset.set(-6.010911896472841);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        // REVERSED since 2026-12-14 (Odometry Check). The 2026-12-09 Foresight run below used FORWARD, so its lateral
        // numbers were measured with strafe read backwards: re-run the Foresight Tuner.
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // CONVERTED 2026-12-15 from 4_BAR to SWINGARM inches (real = measured x1.5): velocities and decelerations x1.5;
    // translational P, coast/brake kV and quadratic braking /1.5; linear braking (seconds) and heading unchanged.
    // Good enough to drive, but re-run the Foresight Tuner. The numbers quoted below are the original 4_BAR ones.
    // Foresight Tuner run 2026-12-14, the first with the Y pod REVERSED (correct), EXCEPT the forward translational
    // P and coast/brake kV. That step reported forward P 613 / 227 and kV 2.54 / 2.16: kV = 1/K means it measured
    // ~0.4 in/s per unit power, i.e. the robot barely moved in that 1.2 s step (blocked, slipping or a hub dropout).
    // Those four keep the 2026-12-09 values below; the forward axis (X pod) was already correct then.
    // Re-run the tuner for a clean set when convenient; if forward P comes out >50 again, that step failed again.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5504383822826858);   // 2026-12-09
                Controller secondaryTranslationalForward = Controller.proportional(0.20337227426899698); // 2026-12-09
                Controller primaryTranslationalLateral = Controller.proportional(0.5325977567965404);
                Controller secondaryTranslationalLateral = Controller.proportional(0.196780639862159);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.027320813419687534));  // 2026-12-09
                c.brake.set(Controller.proportionalFeedforward(0.023222691406734403)); // 2026-12-09

                c.headingFeedback.set(Controller.proportional(6.032477496638818));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05956291885909946, 0.004123962511797802));

                c.linearBrakeCoefficients.set(Matrix.diag(0.2181484351960249, 0.18057880457989775));
                c.quadraticBrakeCoefficients.set(Matrix.diag(-0.0010563912746499506, -0.0013744540071587545));

                c.maxAchievableForwardVelocity.set(58.517129815370815);
                c.maxAchievableStrafeVelocity.set(61.33766565145943);
                c.naturalForwardDeceleration.set(41.11716989260888);
                c.naturalStrafeDeceleration.set(69.97719073973045);
            }
    );
    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
