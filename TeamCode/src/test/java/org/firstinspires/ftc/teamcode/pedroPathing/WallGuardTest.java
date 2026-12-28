package org.firstinspires.ftc.teamcode.pedroPathing;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.opmodes.autonomous.GideonAuto;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.GideonSafe;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.GideonSafeBlue;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.GideonSafeBlue2;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.GideonSafeBlueFlower;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.GideonSafeRed2;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.GideonSafeRedFlower;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.Map;
import java.util.TreeMap;

public class WallGuardTest {
    private static final Velocity STILL = new Velocity(0, 0, 0);
    private final WallGuard guard = new WallGuard();

    @Test
    public void removesOnlyThePowerTowardTheWall() {
        // Facing the bottom wall, touching it: forward = into the wall, strafe = along it
        DrivePowers p = guard.limit(new DrivePowers(1, 0.4, 0.1), new Pose(56, 7.5, Math.toRadians(270)), STILL, true, 0);
        assertEquals(0, p.forward(), 1e-9);
        assertEquals(0.4, p.strafe(), 1e-9);
        assertEquals(0.1, p.turn(), 1e-9);
        // Backing away from it is allowed
        assertEquals(-1, guard.limit(new DrivePowers(-1, 0, 0), new Pose(56, 7.5, Math.toRadians(270)), STILL, true, 0).forward(), 1e-9);
        // Far enough standing, too close at full speed
        Pose nearRight = new Pose(130, 72, 0);
        assertEquals(1, guard.limit(new DrivePowers(1, 0, 0), nearRight, STILL, true, 0).forward(), 1e-9);
        assertEquals(0, guard.limit(new DrivePowers(1, 0, 0), nearRight, new Velocity(70, 0, 0), true, 0).forward(), 1e-9);
    }

    @Test
    public void stopsWhenStuckUntilThePathIsGivenUp() {
        DrivePowers drive = new DrivePowers(0.5, 0, 0);
        Pose middle = new Pose(72, 72, 0);
        guard.limit(drive, middle, STILL, false, 0); // holding: never counts
        guard.limit(drive, middle, STILL, false, 5);
        guard.limit(drive, middle, STILL, true, 6);
        guard.limit(drive, middle, new Velocity(20, 0, 0), true, 6.5); // moved: starts over
        guard.limit(drive, middle, STILL, true, 7);
        guard.limit(drive, middle, STILL, true, 7.6);
        assertFalse(guard.stopped());
        guard.limit(drive, middle, STILL, true, 7.8);
        assertTrue(guard.stopped());
        assertEquals(0, guard.limit(drive, middle, new Velocity(20, 0, 0), true, 8).forward(), 1e-9);
        assertEquals(0, guard.limit(drive, middle, STILL, true, 60).forward(), 1e-9);
        guard.limit(drive, middle, STILL, false, 61);
        assertEquals(0.5, guard.limit(drive, middle, STILL, true, 62).forward(), 1e-9);
    }

    /**
     * Drives every auto's paths with the real Pedro follower and a simple simulated robot. Catches points too close to a
     * wall. The simulated robot is a rough model: passing doesn't prove the real one drives well. Add new autos here.
     */
    @Test
    public void noAutoHitsAWall() throws Exception {
        for (Class<?> auto : new Class<?>[]{GideonAuto.class, GideonSafe.class, GideonSafeBlue.class,
                GideonSafeRed2.class, GideonSafeBlue2.class, GideonSafeRedFlower.class, GideonSafeBlueFlower.class}) {
            for (GideonSafe.Park park : GideonSafe.Park.values()) {
                boolean safe = GideonSafe.class.isAssignableFrom(auto);
                if (park == GideonSafe.Park.STAY || !safe && park != GideonSafe.Park.MIDDLE) continue;
                driveAuto(auto, park);
            }
        }
    }

    /** The arm stops the robot ~6 in before the end of the path into the flower. Backing out must not push into it first. */
    @Test
    public void backsOutOfTheFlowerFromWhereItGotStuck() {
        GideonSafeRedFlower auto = new GideonSafeRedFlower();
        Simulation sim = new Simulation(new Pose(47.4, 125, Math.toRadians(90)));
        sim.follower.follow(auto.path9());
        double highest = 0;
        for (int i = 0; i < 150; i++) {
            sim.step("backing out");
            highest = Math.max(highest, sim.pose.y());
        }
        assertTrue("pushed into the flower, up to y " + highest, highest < 125.5);
        assertEquals(112, sim.pose.y(), 1.5);
    }

    /** Blue = red turned 180 degrees around the field center, so both must drive the same route seen from their own side. */
    @Test
    public void blueFlowerIsRedTurnedAround() throws Exception {
        Simulation r = new Simulation(new Pose(56, 9.2349, Math.PI)), b = new Simulation(new Pose(88, 134.7651, 0));
        for (int i : new int[]{1, 2, 3, 6, 7, 8, 9, 10, 11, 12}) { // 4 and 5 are the park without the flower
            Path red = (Path) GideonSafeRedFlower.class.getMethod("path" + i).invoke(new GideonSafeRedFlower());
            Path blue = (Path) GideonSafeBlueFlower.class.getMethod("path" + i).invoke(new GideonSafeBlueFlower());
            r.follower.follow(red);
            b.follower.follow(blue);
            for (int step = 0; step < 200; step++) {
                r.step("red");
                b.step("blue");
            }
            assertEquals("path " + i, 144 - r.pose.x(), b.pose.x(), 0.01);
            assertEquals("path " + i, 144 - r.pose.y(), b.pose.y(), 0.01);
            assertEquals("path " + i, -1, Math.cos(r.pose.heading() - b.pose.heading()), 1e-4);
        }
    }

    private static void driveAuto(Class<?> auto, GideonSafe.Park park) throws Exception {
        Object opMode = auto.getConstructor().newInstance();
        if (opMode instanceof GideonSafe) ((GideonSafe) opMode).choosePark(park);
        Map<Integer, Path> paths = new TreeMap<>();
        for (Method m : auto.getMethods()) {
            if (m.getReturnType() == Path.class) {
                paths.put(Integer.parseInt(m.getName().substring(4)), (Path) m.invoke(opMode));
            }
        }
        if (opMode instanceof GideonSafeRedFlower) { // these two are its park without the flower: GideonSafe's own, driven above
            paths.remove(4);
            paths.remove(5);
        }
        Field start = (opMode instanceof GideonSafe ? GideonSafe.class : auto).getDeclaredField("start");
        start.setAccessible(true);
        Simulation sim = new Simulation((Pose) start.get(opMode));
        for (Map.Entry<Integer, Path> path : paths.entrySet()) {
            sim.drive(path.getValue(), auto.getSimpleName() + " path " + path.getKey());
        }
        System.out.printf("%s %s: %.1f s driving (%.1f s without the pauses), closest to a wall %.1f in%n", auto.getSimpleName(), opMode instanceof GideonSafe ? park : "", sim.time, sim.moving, sim.closest);
    }

    private static class Simulation implements Localizer {
        static final double DT = 0.02;
        Pose pose;
        double forward, left, omega; // robot directions, inches/s and radians/s
        double time, moving, closest = 99; // moving: time without the 1 s after each path
        final Follower follower;
        final Drive drivetrain;

        Simulation(Pose start) {
            pose = start;
            DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(getClass().getClassLoader(),
                    new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> null);
            drivetrain = new Drive(new HardwareMap(null, null) {
                @Override
                public <T> T get(Class<? extends T> type, String name) {
                    return type.cast(motor);
                }
            });
            Constants.foresightConfig.maxPathSpeed.set(Constants.AUTO_SPEED);
            follower = new Follower(this, drivetrain, new Foresight(Constants.foresightConfig));
            drivetrain.setFollower(follower);
        }

        void drive(Path path, String name) {
            follower.follow(path);
            double end = time + 15;
            double begin = time;
            while (follower.following()) {
                step(name);
                assertTrue(name + " never finished, at " + pose, time < end);
            }
            moving += time - begin;
            System.out.printf("  %s: %.1f s%n", name, time - begin);
            for (int i = 0; i < 50; i++) step(name); // 1 s holding the end
        }

        void step(String name) {
            follower.update(DT);
            double[] w = drivetrain.wheelPowers;
            double k = DT / 0.2; // reaches its speed in about 0.2 s
            forward += ((w[0] + w[1] + w[2] + w[3]) / 4 * 71 - forward) * k;
            left += ((-w[0] + w[1] + w[2] - w[3]) / 4 * 63 - left) * k;
            omega += ((-w[0] + w[1] - w[2] + w[3]) / 4 * 6 - omega) * k;
            Velocity v = state().velocity();
            pose = new Pose(pose.x() + v.vx * DT, pose.y() + v.vy * DT, pose.heading() + omega * DT);
            time += DT;

            double reach = WallGuard.ROBOT_HALF_SIZE * (Math.abs(Math.cos(pose.heading())) + Math.abs(Math.sin(pose.heading())));
            double gap = Math.min(Math.min(pose.x(), pose.y()), WallGuard.FIELD_SIZE - Math.max(pose.x(), pose.y())) - reach;
            closest = Math.min(closest, gap);
            // The start poses touch the wall (up to 0.6 in "inside" it)
            assertTrue(name + " hits a wall at " + pose, gap > -0.7);
        }

        @Override
        public MotionState state() {
            double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
            return MotionState.ofVelocity(pose, new Velocity(forward * cos - left * sin, forward * sin + left * cos, omega));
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

    /** The real drivetrain class; the guard's stuck timer uses the real clock, so it never triggers here. */
    private static class Drive extends HoldBrakeMecanum {
        Drive(HardwareMap map) {
            super(map, Constants.drivetrainConfig);
        }
    }
}
