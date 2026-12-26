package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Drivetrain, backed by the Pedro Pathing {@link Follower}.
 * <p>
 * TeleOp and Autonomous share this one drivetrain: the same motors, odometry (Pinpoint) and pose.
 * Motor names, directions and brake mode live in {@link Constants}. Autonomous passes
 * {@link #getFollower()} to the SolversLib Pedro commands (FollowPathCommand, TurnCommand, ...).
 * <p>
 * Units: inches, degrees, inches per second. Position and heading come from the Pinpoint, so there are
 * no drive-motor encoders to reset: use {@link #setPose} / {@link #resetHeading} / {@link #resetDistance}.
 * <p>
 * {@link #periodic()} calls {@code follower.update()} every loop, so OpModes must NOT also call it.
 */
public class Drivetrain extends SubsystemBase {
    /** Below this speed (inches/s) and turn rate (degrees/s) the robot counts as stopped. */
    public static double MOVING_SPEED_THRESHOLD = 1.0;
    public static double MOVING_TURN_THRESHOLD = 5.0;

    // Heading hold: while driving without the turn stick, steer back to the heading we had, so the robot goes straight
    public static double HOLD_KP = 1.0;         // turn power per radian. Lower if it wiggles, raise if it still curves
    public static double HOLD_MAX_POWER = 0.3;
    public static final double STICK_DEADBAND = 0.05;
    private static final double HOLD_START_TURN_SPEED = 30; // degrees/s: let a turn die down before holding

    private final Follower follower;
    private final Telemetry telemetry;

    private double speedMultiplier = 0.7;
    private double distanceTraveled = 0;
    private Pose lastPose;
    private boolean fieldCentric = true;
    private double heldHeading = Double.NaN; // radians, NaN = not holding

    public Drivetrain(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        follower = Constants.createFollower(hardwareMap);
        lastPose = follower.pose();
    }

    // ------------ Driving ------------

    /**
     * Field-centric driving. Holds the heading while driving with the turn stick released, and gives sideways
     * more power because mecanum wheels strafe slower (otherwise the robot veers when it isn't facing straight).
     */
    public void driveFieldCentric(double forward, double left, double turn) {
        double heading = follower.pose().heading();
        double turnPower = turn * speedMultiplier;

        if (Math.abs(turn) > STICK_DEADBAND || Math.hypot(forward, left) < STICK_DEADBAND) {
            heldHeading = Double.NaN;
        } else {
            if (Double.isNaN(heldHeading) && Math.abs(getTurnSpeed()) < HOLD_START_TURN_SPEED) heldHeading = heading;
            if (!Double.isNaN(heldHeading)) turnPower = holdTurnPower(heldHeading, heading);
        }
        fieldCentric(forward, left, turnPower, heading);
    }

    private void fieldCentric(double forward, double left, double turnPower, double heading) {
        DrivePowers powers = ManualDrive.fieldCentric(
                forward * speedMultiplier, left * speedMultiplier, turnPower, heading);
        // Top speeds measured by the Foresight Tuner
        double strafeScale = Constants.foresightConfig.maxAchievableForwardVelocity.get()
                / Constants.foresightConfig.maxAchievableStrafeVelocity.get();
        follower.manual(powers.forward(), powers.strafe() * strafeScale, powers.turn());
    }

    /** Turn power (+ = counterclockwise) back to {@code target}, the short way around. Pure math, unit tested. */
    static double holdTurnPower(double target, double heading) {
        double error = Math.IEEEremainder(target - heading, 2 * Math.PI);
        return Math.max(-HOLD_MAX_POWER, Math.min(HOLD_MAX_POWER, error * HOLD_KP));
    }

    /** TeleOp driving in the selected mode, see {@link #toggleFieldCentric()}. */
    public void drive(double forward, double left, double turn) {
        if (fieldCentric) driveFieldCentric(forward, left, turn); else driveRobotCentric(forward, left, turn);
    }

    /** Drives with the sticks while something else (aiming) does the turning, so without the heading hold. */
    public void driveWhileAiming(double forward, double left, double turn) {
        heldHeading = Double.NaN;
        if (Math.hypot(forward, left) < STICK_DEADBAND) forward = left = 0; // stick drift must not spoil the aim
        if (fieldCentric) fieldCentric(forward, left, turn * speedMultiplier, follower.pose().heading()); else driveRobotCentric(forward, left, turn);
    }

    /** Switches between field-centric and robot-centric (forward = toward the intake, needs no heading: the backup). */
    public void toggleFieldCentric() {
        fieldCentric = !fieldCentric;
    }

    /**
     * Robot-centric driving.
     */
    public void driveRobotCentric(double forward, double left, double turn) {
        heldHeading = Double.NaN;

        follower.manual(
                forward * speedMultiplier,
                left * speedMultiplier,
                turn * speedMultiplier
        );
    }

    /**
     * Stops the drivetrain.
     */
    public void stop() {
        heldHeading = Double.NaN;
        follower.manual(0, 0, 0);
    }

    /**
     * Sets manual driving speed multiplier (0-1).
     */
    public void setSpeedMultiplier(double multiplier) {
        speedMultiplier = Math.max(0, Math.min(1, multiplier));
    }

    public double getSpeedMultiplier() {
        return speedMultiplier;
    }

    // ------------ Heading and position ------------

    /**
     * Current heading in degrees (0 = the direction set by the last reset).
     */
    public double getHeading() {
        return Math.toDegrees(follower.pose().heading());
    }

    /**
     * Makes the robot's current facing the new 0 (the new "forward" for field-centric driving).
     */
    public void resetHeading() {
        setHeading(0);
    }

    /** Tells the robot which way it points now, in radians. Keeps the position. */
    public void setHeading(double heading) {
        Pose pose = follower.pose();
        setPose(new Pose(pose.x(), pose.y(), heading));
    }

    /**
     * Position on the field: x, y in inches, heading in radians.
     */
    public Pose getPose() {
        return follower.pose();
    }

    /**
     * Tells the robot where it is (e.g. the start position of an auto).
     */
    public void setPose(Pose pose) {
        follower.setPose(pose);
        lastPose = pose; // a teleport isn't distance traveled
        heldHeading = Double.NaN; // the old one means another direction now: holding it would spin the robot
    }

    // ------------ Distance ------------

    /** Total distance driven in inches since the last {@link #resetDistance()} (like a car's trip meter). */
    public double getDistanceTraveled() {
        return distanceTraveled;
    }

    public void resetDistance() {
        distanceTraveled = 0;
    }

    // ------------ Status ------------

    /** Driving speed in inches per second (any direction). */
    public double getSpeed() {
        Velocity velocity = follower.velocity();
        return Math.hypot(velocity.vx, velocity.vy);
    }

    /** Turning speed in degrees per second (+ = counterclockwise). */
    public double getTurnSpeed() {
        return Math.toDegrees(follower.velocity().omega);
    }

    /** True while the robot is driving or turning. */
    public boolean isMoving() {
        return getSpeed() > MOVING_SPEED_THRESHOLD || Math.abs(getTurnSpeed()) > MOVING_TURN_THRESHOLD;
    }

    /** True while an autonomous path / turn / hold is running. */
    public boolean isBusy() {
        return follower.isBusy();
    }

    /** True if the motors brake when you let go of the sticks (set in Constants: manualBrakeMode). */
    public boolean isBrakeMode() {
        return Constants.drivetrainConfig.manualBrakeMode.get();
    }

    public Follower getFollower() {
        return follower;
    }

    @Override
    public void periodic() {
        follower.update();

        Pose pose = follower.pose();
        distanceTraveled += pose.distance(lastPose);
        lastPose = pose;

        telemetry.addData("Drive mode", fieldCentric ? "FIELD (stick up = away from driver)" : "ROBOT (stick up = toward the intake)");
        telemetry.addData("Position", "x %.1f  y %.1f  heading %.1f°", pose.x(), pose.y(), getHeading());
        telemetry.addData("Speed", "%.1f in/s  turn %.0f°/s%s", getSpeed(), getTurnSpeed(), isMoving() ? "" : "  (stopped)");
        telemetry.addData("Distance", "%.1f in", distanceTraveled);
        telemetry.addData("Speed multiplier", "%.2f", speedMultiplier);
    }
}
