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
        // REVERSED since 2026-12-14 (Odometry Check). The 2026-12-09 Foresight run below used FORWARD, so its lateral
        // numbers were measured with strafe read backwards: re-run the Foresight Tuner.
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Foresight Tuner run 2026-12-15 (second run, Swingarm pods), as the tuner printed it except the
    // two forward P: it gave 4.812206306158908 / 1.7779816456050406 (9x the strafe ones) and the robot jittered a lot at the
    // end of a path (coolthing, 2026-12-23). They are from the 2026-12-09 run (converted) until the re-tune, which is
    // needed anyway: parts and weight were added. A good forward P is near the strafe one; if far above it, run again.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5504383822826858);
                Controller secondaryTranslationalForward = Controller.proportional(0.20337227426899698);
                Controller primaryTranslationalLateral = Controller.proportional(0.5150791967931047);
                Controller secondaryTranslationalLateral = Controller.proportional(0.19030800004543394);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014611270512211167));
                c.brake.set(Controller.proportionalFeedforward(0.012419579935379491));

                c.headingFeedback.set(Controller.proportional(5.8045254107829845));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05508342316105319, 0.004996604085141823));

                c.linearBrakeCoefficients.set(Matrix.diag(0.12822008633036486, 0.04807117838591908));
                c.quadraticBrakeCoefficients.set(Matrix.diag(7.390613784226757E-4, 0.0020497246597357245));

                c.maxAchievableForwardVelocity.set(70.95782406622786);
                c.maxAchievableStrafeVelocity.set(62.81204243427235);
                c.naturalForwardDeceleration.set(41.10661810266447);
                c.naturalStrafeDeceleration.set(72.17693123054212);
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
