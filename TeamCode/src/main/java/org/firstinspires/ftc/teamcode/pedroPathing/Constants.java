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
 * Pedro Pathing 3.0 constants. The values below are placeholders: run the AutoTune procedures in
 * {@link Tuning} (see https://pedropathing.com/docs/pathing/tuning) and paste the generated configs here.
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
        // Chosen by hand 2026-11-30 after swapping the X/Y pod cables (tuner runs disagreed: 4.4/3.7, 5.2/4.4).
        // xPodOffset = how far LEFT of center the X (forward) pod is, yPodOffset = how far FORWARD the Y pod is.
        // If Odometry Check step 3 (turn in place) shows x/y drifting, these are the first suspect.
        c.xPodOffset.set(3.028409161905604);
        c.yPodOffset.set(7.2507152407188125);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // From this robot's Foresight Tuner, 2026-11-30 (after the pod cable swap). Re-run the tuner and paste over this
    // block after drivetrain/odometry changes. Known oddities from this run: the strafe quadraticBrake is slightly
    // negative and naturalForwardDeceleration is much lower than strafe; both still give sane (conservative) braking
    // up to the max velocities below, but they're the first suspects if paths stop early or overshoot.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.4282414958156647);
                Controller secondaryTranslationalForward = Controller.proportional(0.15822378988037444);
                Controller primaryTranslationalLateral = Controller.proportional(1.0986802048351407);
                Controller secondaryTranslationalLateral = Controller.proportional(0.4059329784108306);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.019820972999262363));
                c.brake.set(Controller.proportionalFeedforward(0.01684782704937301));

                c.headingFeedback.set(Controller.proportional(4.820159818156044));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.050307323669426, 0.0064941785111944025));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10513600811871657, 0.14241635576869124));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015354540491076267, -8.868000412974931E-4));

                c.maxAchievableForwardVelocity.set(48.69827843598643);
                c.maxAchievableStrafeVelocity.set(38.21524934239632);
                c.naturalForwardDeceleration.set(24.70305155487323);
                c.naturalStrafeDeceleration.set(101.21930602770874);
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
