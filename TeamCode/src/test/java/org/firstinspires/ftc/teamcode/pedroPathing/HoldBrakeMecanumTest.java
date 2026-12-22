package org.firstinspires.ftc.teamcode.pedroPathing;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.junit.Test;

import java.lang.reflect.Proxy;

/** Runs the real Follower with fake motors and a fake position. */
public class HoldBrakeMecanumTest {
    private ZeroPowerBehavior behavior;

    @Test
    public void floatsOnThePathAndBrakesAtItsEnd() {
        DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    if (method.getName().equals("setZeroPowerBehavior")) behavior = (ZeroPowerBehavior) args[0];
                    return null;
                });
        HardwareMap map = new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> type, String name) {
                return type.cast(motor);
            }
        };
        FakeLocalizer localizer = new FakeLocalizer();
        HoldBrakeMecanum drivetrain = new HoldBrakeMecanum(map, Constants.drivetrainConfig);
        Follower follower = new Follower(localizer, drivetrain, new Foresight(Constants.foresightConfig));
        drivetrain.setFollower(follower);

        Pose start = new Pose(40, 40, 0);
        Pose end = new Pose(80, 40, 0);
        localizer.setPose(start);
        follower.follow(Paths.line(start, end).linear(start, end));
        follower.update(0.02);
        assertEquals(ZeroPowerBehavior.FLOAT, behavior);

        localizer.setPose(end);
        for (int i = 0; i < 3; i++) follower.update(0.02);
        assertTrue(follower.holding());
        assertEquals(ZeroPowerBehavior.BRAKE, behavior);

        follower.follow(Paths.line(end, start).linear(end, start));
        follower.update(0.02);
        assertEquals(ZeroPowerBehavior.FLOAT, behavior);
    }

    private static class FakeLocalizer implements Localizer {
        private MotionState state = MotionState.zero();

        @Override
        public void setPose(Pose pose) {
            state = MotionState.zero().withPose(pose);
        }

        @Override
        public MotionState state() {
            return state;
        }

        @Override
        public void update() {
        }

        @Override
        public void reset() {
        }
    }
}
