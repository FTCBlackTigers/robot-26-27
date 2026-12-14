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
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // Pinpoint Tuner 2026-12-14 gave 4.138 / +4.007 with yPodDirection FORWARD, but Odometry Check (push left ->
        // y must go up) says the Y pod is REVERSED, and the Hold Test only returns to place with REVERSED. The tuner
        // measures the offsets with the direction it detected, so a backwards Y pod flips the sign of yPodOffset:
        // hence -4.007 here. Check with Odometry Check step 3 (turn in place); if it WARNs about drift, try +4.007.
        // xPodOffset = how far LEFT of center the X (forward) pod is, yPodOffset = how far FORWARD the Y pod is.
        c.xPodOffset.set(4.138213029996617);
        c.yPodOffset.set(-4.007274597648561);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        // REVERSED since 2026-12-14 (Odometry Check). The 2026-12-09 Foresight run below used FORWARD, so its lateral
        // numbers were measured with strafe read backwards: re-run the Foresight Tuner.
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // From this robot's Foresight Tuner re-run, committed 2026-12-09. Re-run the tuner and paste over this block after
    // drivetrain/odometry changes. vs the 2026-11-30 run: brake coefficients are now all positive and strafe decel is
    // sane (43 vs 101), but primaryTranslationalLateral jumped ~7x (1.10 -> 7.59). If the robot shakes/oscillates
    // sideways while holding a pose or at the end of a path, lower the lateral P values first.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.8256575734240287);
                Controller secondaryTranslationalForward = Controller.proportional(0.3050584114034955);
                Controller primaryTranslationalLateral = Controller.proportional(7.587648676983449);
                Controller secondaryTranslationalLateral = Controller.proportional(2.803433440438714);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.0409812201295313));
                c.brake.set(Controller.proportionalFeedforward(0.03483403711010161));

                c.headingFeedback.set(Controller.proportional(6.022191431986369));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0659895319682848, 0.0026983192477263193));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10438384210830993, 0.09617926690329463));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0017174698851656204, 0.0011205227308261822));

                c.maxAchievableForwardVelocity.set(45.7184946303238);
                c.maxAchievableStrafeVelocity.set(36.88455492177921);
                c.naturalForwardDeceleration.set(23.936584985613166);
                c.naturalStrafeDeceleration.set(43.16121976915876);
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
