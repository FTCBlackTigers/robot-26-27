package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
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
        c.manualBrakeMode.set(true); // TeleOp: BRAKE when the sticks are released (paths FLOAT, holding the end of a path BRAKE: HoldBrakeMecanum)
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
        // REVERSED since 2026-12-14 (Odometry Check). Foresight runs before that read strafe backwards.
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Foresight Tuner run 2026-12-23, exactly as printed, after weight and protection were added. Not yet driven.
    // The robot touched the hive during (probably) Strafe Braking, but its result is within ~5% of the 2026-12-15 run.
    // Check a new run before using it: forward P should be near the strafe one. On 2026-12-15 it came out 9x higher
    // (4.81 / 1.78) and the robot jittered a lot at the end of a path.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.36394499309277023);
                Controller secondaryTranslationalForward = Controller.proportional(0.1344679501584592);
                Controller primaryTranslationalLateral = Controller.proportional(0.6842411503412846);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2528088217908399);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013645378974404054));
                c.brake.set(Controller.proportionalFeedforward(0.011598572128243445));

                c.headingFeedback.set(Controller.proportional(5.555868825172663));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05347045556063314, 0.006929582002827501));

                c.linearBrakeCoefficients.set(Matrix.diag(0.12236553034980571, 0.054214431757053684));
                c.quadraticBrakeCoefficients.set(Matrix.diag(8.790935604275788E-4, 0.002067427111257495));

                c.maxAchievableForwardVelocity.set(79.5449671072771);
                c.maxAchievableStrafeVelocity.set(60.201037226231236);
                c.naturalForwardDeceleration.set(37.11065191270217);
                c.naturalStrafeDeceleration.set(69.91154080600823);
            }
    );

    /**
     * Speed limit for every auto path (0-1, part of the top speed). Lowered 2026-12-23 because autos hit the wall. Raise it
     * in small steps once they drive right. Pedro limits the speed, not the motor power, and braking stays full.
     */
    public static double AUTO_SPEED = 0.5;

    public static Follower createFollower(HardwareMap hardwareMap) {
        foresightConfig.maxPathSpeed.set(AUTO_SPEED); // here, so pasting a new tuner result can't lose it
        HoldBrakeMecanum drivetrain = new HoldBrakeMecanum(hardwareMap, drivetrainConfig);
        Follower follower = new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                drivetrain,
                new Foresight(foresightConfig)
        );
        drivetrain.setFollower(follower);
        return follower;
    }
}
