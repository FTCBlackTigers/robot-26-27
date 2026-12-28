package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.automations.AimAndShoot;
import org.firstinspires.ftc.teamcode.commands.intake.FeedAtSpeed;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.GideonSafe;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.GideonSafeRedFlower;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.HoldBrakeMecanum;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Funnel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shootingCalc;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;

/** Presses the real TeleOp buttons, and runs the SAFE auto, on a fake robot: a wrong command setup would otherwise only crash at INIT on the robot. */
public class TeleOpButtonsTest {
    private final Map<String, Double> power = new HashMap<>();
    private final Gamepad driver = new Gamepad(), operator = new Gamepad();
    private double aimTx = 0, flywheelRpm = 2200;
    private long feedMs, autoFeedMs, settleMs;
    private double restMs;
    private int goalFace = 30;
    private Robot robot;
    private Runnable whenFunnelStops = () -> { };

    @Before
    public void setUp() throws Exception {
        feedMs = AimAndShoot.FEED_MS;
        AimAndShoot.FEED_MS = 400;
        autoFeedMs = AimAndShoot.AUTO_FEED_MS;
        AimAndShoot.AUTO_FEED_MS = 1000;
        settleMs = AimAndShoot.AUTO_SETTLE_MS;
        AimAndShoot.AUTO_SETTLE_MS = 200;
        restMs = FeedAtSpeed.REST_MS;
        FeedAtSpeed.REST_MS = 0; // funnel stays on, so the tests can check it at any moment

        HardwareMap map = new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> type, String name) {
                return type.cast(motor(name));
            }

            @Override
            public <T> T tryGet(Class<? extends T> type, String name) {
                return null;
            }
        };
        map.voltageSensor.put("battery", (VoltageSensor) Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class<?>[]{VoltageSensor.class}, (p, m, a) -> m.getReturnType() == double.class ? (Object) 12.0 : m.getName().equals("hashCode") ? (Object) 1 : null));
        Telemetry telemetry = (Telemetry) Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class<?>[]{Telemetry.class}, (p, m, a) -> null);

        // Without the constructors, because those need a Pinpoint
        Drivetrain drivetrain = allocate(Drivetrain.class);
        HoldBrakeMecanum wheels = new HoldBrakeMecanum(map, Constants.drivetrainConfig);
        Follower follower = new Follower(new StandingStill(), wheels, new Foresight(Constants.foresightConfig));
        wheels.setFollower(follower);
        set(drivetrain, "follower", follower);
        set(drivetrain, "telemetry", telemetry);
        set(drivetrain, "lastPose", follower.pose());
        set(drivetrain, "speedMultiplier", 0.7);

        CommandScheduler.getInstance().reset();
        robot = allocate(Robot.class);
        set(robot, "drivetrain", drivetrain);
        set(robot, "intake", new Intake(map, telemetry));
        set(robot, "shooter", new Shooter(map, telemetry));
        set(robot, "shootingCalc", new shootingCalc());
        set(robot, "funnel", new Funnel(map, telemetry));
        set(robot, "flower", new Flower(map, telemetry));
        set(robot, "limelight", new Limelight(map, telemetry) {
            @Override
            public boolean hasGoal() {
                return true;
            }

            @Override
            public int getGoalFace() {
                return goalFace;
            }

            @Override
            public double getAimTx() {
                return aimTx;
            }

            @Override
            public double getDistanceFromTarget() {
                return 55;
            }
        });
        CommandScheduler.getInstance().registerSubsystem(robot.shooter, robot.drivetrain, robot.intake, robot.funnel);
        robot.configureTeleOp(driver, operator);
        run(50);
    }

    @After
    public void tearDown() {
        AimAndShoot.FEED_MS = feedMs;
        AimAndShoot.AUTO_FEED_MS = autoFeedMs;
        FeedAtSpeed.REST_MS = restMs;
        AimAndShoot.AUTO_SETTLE_MS = settleMs;
        CommandScheduler.getInstance().reset();
    }

    /** Stick up = toward the intake at any heading, and driver Y (used to switch the mode) changes nothing. */
    @Test
    public void stickUpDrivesTowardTheIntake() throws Exception {
        robot.drivetrain.setPose(new Pose(0, 0, Math.PI / 2));
        driver.y = true;
        run(40);
        driver.y = false;
        driver.left_stick_y = -1;
        run(60);
        for (String wheel : new String[]{"LF", "RF", "LB", "RB"}) assertEquals(wheel, 0.7, power.get(wheel), 0.01);
    }

    @Test
    public void oneButtonShotFeedsAndEnds() throws Exception {
        pressX();
        run(400);
        assertTrue("feeding", power.get("INTAKE2") < 0);
        run(600);
        assertEquals("over", 0, power.get("INTAKE2"), 0);
        assertEquals("over", 0, power.get("SHOOTER"), 0);
    }

    /** Only the funnel shoots (team decision 2026-12-26); it waits for the flywheel after a ball. */
    @Test
    public void shotUsesOnlyTheFunnel() throws Exception {
        pressX();
        run(350);
        assertTrue(power.get("INTAKE2") < 0);
        assertEquals("intake", 0, power.get("INTAKE"), 0);
        flywheelRpm = 2000;
        run(60);
        assertEquals("funnel waits", 0, power.get("INTAKE2"), 0);
        assertEquals("intake", 0, power.get("INTAKE"), 0);
        flywheelRpm = 2200;
        run(60);
        assertTrue(power.get("INTAKE2") < 0);
    }

    @Test
    public void shotEndsRightAfterTheFourthBall() throws Exception {
        AimAndShoot.AUTO_FEED_MS = 10000;
        Command shot = new AimAndShoot(robot, () -> { });
        CommandScheduler.getInstance().schedule(shot);
        for (int ball = 1; ball <= 4; ball++) {
            assertTrue("before ball " + ball, CommandScheduler.getInstance().isScheduled(shot));
            runUntil("push " + ball, 1000, () -> power.get("INTAKE2") < 0);
            flywheelRpm = 2050;
            run(60);
            flywheelRpm = 2200;
        }
        run(60);
        assertFalse("all 4 are out", CommandScheduler.getInstance().isScheduled(shot));
        for (String motor : new String[]{"INTAKE2", "SHOOTER"}) assertEquals(motor, 0, power.get(motor), 0);
    }

    /** The hive didn't tip, so the second shot sees the first basket's tags again, or none: it must keep the balls. */
    @Test
    public void flowerAutoKeepsTheBallsWhenTheHiveDidNotTip() throws Exception {
        long timeout = AimAndShoot.READY_TIMEOUT_MS;
        AimAndShoot.READY_TIMEOUT_MS = 700;
        try {
            Command auto = new TestFlower(robot).routineThenRelease();
            CommandScheduler.getInstance().schedule(auto);
            runUntil("preload", 3000, () -> power.get("INTAKE2") < 0);
            runUntil("arm down", 6000, () -> robot.flower.isOpen());
            runUntil("arm folded again", 8000, () -> !robot.flower.isOpen());
            runUntil("the end", 8000, () -> {
                assertEquals("never feeds again", 0, power.get("INTAKE2"), 0);
                return !CommandScheduler.getInstance().isScheduled(auto);
            });
            assertEquals(0, power.get("SHOOTER"), 0);
        } finally {
            AimAndShoot.READY_TIMEOUT_MS = timeout;
        }
    }

    /** Nobody wants to wait for an empty robot. */
    @Test
    public void shotEndsSoonAfterTheLastBall() throws Exception {
        AimAndShoot.AUTO_FEED_MS = 10000;
        Command shot = new AimAndShoot(robot, () -> { });
        CommandScheduler.getInstance().schedule(shot);
        runUntil("feeding", 1000, () -> power.get("INTAKE2") < 0);
        flywheelRpm = 2050; // one ball
        run(60);
        flywheelRpm = 2200;
        run(800);
        assertTrue("maybe another one", CommandScheduler.getInstance().isScheduled(shot));
        runUntil("empty", 800, () -> !CommandScheduler.getInstance().isScheduled(shot));
        for (String motor : new String[]{"INTAKE2", "SHOOTER"}) assertEquals(motor, 0, power.get(motor), 0);
    }

    @Test
    public void waitsUntilTheAimIsSteadyBeforeTheFirstBall() throws Exception {
        AimAndShoot.AUTO_SETTLE_MS = 400;
        CommandScheduler.getInstance().schedule(new AimAndShoot(robot, () -> { }));
        run(250);
        aimTx = 4; // swings away for a moment
        run(30);
        aimTx = 0;
        run(300);
        assertEquals("starts counting again", 0, power.get("INTAKE2"), 0);
        runUntil("feeding", 400, () -> power.get("INTAKE2") < 0);
    }

    /** 2026-12-27: 4 balls left in 2 bursts of 2. The funnel must stop by itself, before the flywheel shows a ball. */
    @Test
    public void funnelPushesOneBallAtATime() throws Exception {
        FeedAtSpeed.REST_MS = 150;
        AimAndShoot.AUTO_FEED_MS = 3000;
        CommandScheduler.getInstance().schedule(new AimAndShoot(robot, () -> { }));
        runUntil("first push", 1000, () -> power.get("INTAKE2") < 0);
        long start = System.nanoTime();
        runUntil("rest without any drop in speed", 1000, () -> power.get("INTAKE2") == 0);
        assertEquals(FeedAtSpeed.FIRST_PUSH_MS, (System.nanoTime() - start) / 1e6, 60);
        run(20);
        flywheelRpm = 2050; // the ball reaches the flywheel during the rest
        run(400);
        assertEquals("waits for the speed", 0, power.get("INTAKE2"), 0);
        flywheelRpm = 2200;
        runUntil("second push", 300, () -> power.get("INTAKE2") < 0);
        runUntil("rest", 1000, () -> power.get("INTAKE2") == 0);
        runUntil("no ball came: pushes again", 400, () -> power.get("INTAKE2") < 0);
        start = System.nanoTime();
        runUntil("rest", 1000, () -> power.get("INTAKE2") == 0);
        assertTrue("longer", (System.nanoTime() - start) / 1e6 > FeedAtSpeed.PUSH_MS + 10);
    }

    @Test
    public void drivingDuringTheShotWorksAndPausesTheFeeding() throws Exception {
        pressX();
        run(350);
        assertTrue(power.get("INTAKE2") < 0);
        driver.left_stick_y = -1;
        run(100);
        assertTrue("wheels turn", Math.abs(power.get("LF")) > 0.3);
        assertEquals("not feeding", 0, power.get("INTAKE2"), 0);
        assertTrue("flywheel stays on", power.get("SHOOTER") > 0);
        aimTx = 20;
        driver.left_stick_y = 0;
        run(100);
        assertEquals("not aimed yet", 0, power.get("INTAKE2"), 0);
        aimTx = 0;
        run(60);
        assertTrue("feeding again", power.get("INTAKE2") < 0);
    }

    @Test
    public void turnStickOrSecondPressCancelsTheShot() throws Exception {
        pressX();
        run(350);
        assertTrue(power.get("INTAKE2") < 0);
        driver.right_stick_x = 1;
        run(100);
        assertEquals("funnel too", 0, power.get("INTAKE2"), 0);
        assertEquals("intake too", 0, power.get("INTAKE"), 0);
        assertEquals(0, power.get("SHOOTER"), 0);
        assertTrue("the driver turns", Math.abs(power.get("LF")) > 0.3);
        driver.right_stick_x = 0;
        pressX();
        run(60);
        assertTrue(power.get("SHOOTER") > 0);
        pressX();
        run(60);
        assertEquals(0, power.get("SHOOTER"), 0);
    }

    /** Crashed the TeleOp on 2026-12-26: "IndexOutOfBoundsException: Index: 2, Size: 2". */
    @Test
    public void turnStickInTheSameLoopAsTheEndOfTheShotDoesNotCrash() throws Exception {
        pressX();
        run(350);
        assertTrue(power.get("INTAKE2") < 0);
        whenFunnelStops = () -> driver.right_stick_x = 1;
        run(700);
        assertEquals("the shot ended", 1, driver.right_stick_x, 0);
        assertEquals(0, power.get("SHOOTER"), 0);
        assertTrue("the driver turns", Math.abs(power.get("LF")) > 0.3);
    }

    @Test
    public void ejectRunsAndCancelsTheShot() throws Exception {
        pressX();
        run(350);
        operator.left_trigger = 1;
        run(60);
        assertTrue("intake turns outward", power.get("INTAKE") < 0);
        assertTrue(power.get("INTAKE2") > 0); // the funnel's "out"
        assertTrue(power.get("SHOOTER") < 0);
        operator.left_trigger = 0;
        run(60);
        for (String motor : new String[]{"INTAKE", "INTAKE2", "SHOOTER"}) assertEquals(motor, 0, power.get(motor), 0);
    }

    /** Mentor request 2026-12-26: arm down = intake on, arm up = off. */
    @Test
    public void intakeFollowsTheFlowerArmExceptWhileShooting() throws Exception {
        assertEquals(0, power.get("INTAKE"), 0);
        pressY();
        assertTrue("arm down", power.get("INTAKE") > 0);
        driver.right_bumper = true;
        run(60);
        assertTrue("RB pushes out", power.get("INTAKE") < 0);
        driver.right_bumper = false;
        run(60);
        assertTrue("on again", power.get("INTAKE") > 0);
        pressX();
        run(350);
        assertTrue("shooting", power.get("INTAKE2") < 0);
        assertEquals("no intake in a shot", 0, power.get("INTAKE"), 0);
        run(600);
        assertTrue("on again after the shot", power.get("INTAKE") > 0);
        pressY();
        assertEquals("arm up", 0, power.get("INTAKE"), 0);
        driver.left_bumper = true;
        run(60);
        assertTrue("LB pulls in", power.get("INTAKE") > 0);
        driver.left_bumper = false;
    }

    @Test
    public void shakeMovesOnlyWhileHeld() throws Exception {
        driver.left_trigger = 1;
        run(60);
        double first = power.get("LF");
        assertTrue(Math.abs(first) > 0.2);
        run(120);
        assertTrue("the other way", power.get("LF") * first < 0);
        driver.left_trigger = 0;
        run(60);
        assertEquals(0, power.get("LF"), 0.01);
        assertFalse(power.get("RB") > 0.01);
    }

    /** The fake robot never moves, so every path is given up as blocked after ~0.6 s. */
    @Test
    public void safeAutoSpinsUpWhileDrivingThenShoots() throws Exception {
        assertEquals(0, power.get("SHOOTER"), 0);
        CommandScheduler.getInstance().schedule(new TestSafe(robot).routineThenRelease());
        run(300);
        assertTrue("flywheel on during path 1", power.get("SHOOTER") > 0);
        assertEquals("not feeding yet", 0, power.get("INTAKE2"), 0);
        run(750);
        assertTrue("feeding", power.get("INTAKE2") < 0);
        assertEquals("without the intake", 0, power.get("INTAKE"), 0);
        run(1000);
        run(2400);
        for (String motor : new String[]{"INTAKE", "INTAKE2", "SHOOTER"}) assertEquals(motor, 0, power.get(motor), 0);
    }

    /** Every path is given up as blocked here too, so this checks the order of the steps, not the driving. */
    @Test
    public void flowerAutoCollectsShootsAgainAndStopsInTimeToPark() throws Exception {
        double parkAt = GideonSafeRedFlower.PARK_AT_S;
        try {
            Command auto = new TestFlower(robot).routineThenRelease();
            CommandScheduler.getInstance().schedule(auto);
            runUntil("preload", 3000, () -> power.get("INTAKE2") < 0);
            assertFalse(robot.flower.isOpen());
            runUntil("arm down after the preload", 6000, () -> robot.flower.isOpen());
            assertEquals("preload shot is over", 0, power.get("SHOOTER"), 0);
            runUntil("collecting", 3000, () -> power.get("INTAKE") > 0);
            runUntil("shaking back", 2000, () -> power.get("LF") < -0.3 && power.get("RF") < -0.3);
            runUntil("and forward", 1000, () -> power.get("LF") > 0.3 && power.get("RF") > 0.3);
            assertTrue("intake on", power.get("INTAKE") > 0);
            goalFace = 34; // the hive tipped: the other basket is up
            runUntil("arm folded again", 6000, () -> !robot.flower.isOpen());
            runUntil("second shot", 3000, () -> power.get("INTAKE2") < 0);
            assertEquals("without the intake", 0, power.get("INTAKE"), 0);
            GideonSafeRedFlower.PARK_AT_S = 0; // time to park
            run(60);
            for (String motor : new String[]{"INTAKE", "INTAKE2", "SHOOTER"}) assertEquals(motor, 0, power.get(motor), 0);
            assertTrue("parking", CommandScheduler.getInstance().isScheduled(auto));
            runUntil("the end", 4000, () -> !CommandScheduler.getInstance().isScheduled(auto));
        } finally {
            GideonSafeRedFlower.PARK_AT_S = parkAt;
        }
    }

    /** Still full of balls then, so there is nothing to collect. */
    @Test
    public void flowerAutoOnlyParksWithoutAPreloadShot() throws Exception {
        long timeout = AimAndShoot.READY_TIMEOUT_MS;
        AimAndShoot.READY_TIMEOUT_MS = 300;
        aimTx = 20;
        try {
            Command auto = new TestFlower(robot).routineThenRelease();
            CommandScheduler.getInstance().schedule(auto);
            runUntil("the end", 6000, () -> {
                assertFalse(robot.flower.isOpen());
                assertEquals("never feeds", 0, power.get("INTAKE2"), 0);
                return !CommandScheduler.getInstance().isScheduled(auto);
            });
        } finally {
            AimAndShoot.READY_TIMEOUT_MS = timeout;
        }
    }

    private static class TestFlower extends GideonSafeRedFlower {
        TestFlower(Robot robot) {
            this.robot = robot;
            gamepad2 = new Gamepad();
            follower = robot.drivetrain.getFollower();
        }

        @Override
        public Command routineThenRelease() {
            return super.routineThenRelease();
        }
    }

    private void runUntil(String what, long timeoutMs, BooleanSupplier done) throws Exception {
        for (long end = System.nanoTime() + timeoutMs * 1_000_000; !done.getAsBoolean(); run(10)) {
            assertTrue("never happened: " + what, System.nanoTime() < end);
        }
    }

    /** Pedro holds the end of the last path, and a partner that pushed the robot away got pushed back (2026-12-26). */
    @Test
    public void autoLetsGoAfterParking() throws Exception {
        CommandScheduler.getInstance().reset(); // no stick driving in an auto: it would let go by itself
        CommandScheduler.getInstance().registerSubsystem(robot.drivetrain);
        Follower follower = robot.drivetrain.getFollower();
        CommandScheduler.getInstance().schedule(new TestSafe(robot) {
            @Override
            protected Command routine() {
                return new InstantCommand(() -> follower.hold(new Pose(60, 60, 0)));
            }
        }.routineThenRelease());
        run(100);
        assertTrue("holding right after the path", follower.holding());
        follower.setPose(new Pose(50, 60, 0));
        run(100);
        assertTrue("drives back while holding", Math.abs(power.get("LF")) > 0.1);
        run(500);
        for (String wheel : new String[]{"LF", "RF", "LB", "RB"}) assertEquals(wheel, 0, power.get(wheel), 0);
    }

    private static class TestSafe extends GideonSafe {
        TestSafe(Robot robot) {
            this.robot = robot;
            follower = robot.drivetrain.getFollower();
        }

        @Override
        public Command routineThenRelease() {
            return super.routineThenRelease();
        }
    }

    /** Pressed and released between two loops, the way the SDK delivers it. */
    private void tapY() {
        for (boolean pressed : new boolean[]{true, false}) {
            Gamepad next = new Gamepad();
            next.copy(operator);
            next.y = pressed;
            operator.copy(next);
        }
    }

    @Test
    public void everyQuickTapOnYMovesTheArmOnce() throws Exception {
        for (int i = 0; i < 6; i++) {
            tapY();
            run(40);
            assertEquals("tap " + (i + 1), i % 2 == 0, robot.flower.isOpen());
        }
    }

    @Test
    public void bumpersTuneTheArmOnlyWhileItIsDown() throws Exception {
        double before = Flower.OPEN;
        try {
            pressRightBumper();
            assertEquals("arm up", before, Flower.OPEN, 1e-9);
            pressY();
            pressRightBumper();
            assertEquals("higher", before - 0.01, Flower.OPEN, 1e-9);
            for (int i = 0; i < 40; i++) robot.flower.adjustDown(0.01);
            assertEquals("limit", 1, Flower.OPEN, 1e-9);
        } finally {
            Flower.OPEN = before;
        }
    }

    private void pressRightBumper() throws Exception {
        operator.right_bumper = true;
        run(40);
        operator.right_bumper = false;
        run(40);
    }

    private void pressY() throws Exception {
        tapY();
        run(40);
    }

    private void pressX() throws Exception {
        operator.x = true;
        run(40);
        operator.x = false;
        run(40);
    }

    /** The commands use the real clock. */
    private void run(long ms) throws Exception {
        for (long end = System.nanoTime() + ms * 1_000_000; System.nanoTime() < end; Thread.sleep(5)) {
            CommandScheduler.getInstance().run();
        }
    }

    /** Remembers its power. The flywheel is at 2200 RPM (the table's speed at 55 in) unless a test slows it. */
    private DcMotorEx motor(String name) {
        power.put(name, 0.0);
        return (DcMotorEx) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{DcMotorEx.class}, (p, m, a) -> {
            if (m.getName().equals("setPower")) {
                boolean stops = name.equals("INTAKE2") && power.get(name) != 0 && (Double) a[0] == 0;
                power.put(name, (Double) a[0]);
                if (stops) whenFunnelStops.run();
            }
            if (m.getName().equals("getPower")) return power.get(name);
            if (m.getName().equals("getVelocity")) return flywheelRpm * Shooter.TICKS_PER_FLYWHEEL_REV / 60;
            return m.getReturnType() == int.class ? (Object) 0 : m.getReturnType() == boolean.class ? (Object) false : null;
        });
    }

    private static <T> T allocate(Class<T> type) throws Exception {
        Field f = Class.forName("sun.misc.Unsafe").getDeclaredField("theUnsafe");
        f.setAccessible(true);
        Object unsafe = f.get(null);
        return type.cast(unsafe.getClass().getMethod("allocateInstance", Class.class).invoke(unsafe, type));
    }

    private static void set(Object target, String name, Object value) throws Exception {
        Field f = target.getClass().getDeclaredField(name);
        f.setAccessible(true);
        f.set(target, value);
    }

    private static class StandingStill implements Localizer {
        private Pose pose = new Pose(0, 0, 0);

        @Override
        public MotionState state() {
            return MotionState.ofVelocity(pose, new Velocity(0, 0, 0));
        }

        @Override
        public void setPose(Pose pose) {
            this.pose = pose;
        }

        @Override
        public void update() {
        }

        @Override
        public void reset() {
        }
    }
}
