package org.firstinspires.ftc.teamcode.opmodes.utilities;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Run this BEFORE the Foresight Tuner, and whenever the tuner says "Safety stop: robot drove forward, but the
 * localizer shows ...". It tells apart the two things that cause that message and says what to change:
 * <ul>
 *     <li>Pinpoint problems (pod cables in the wrong ports, pod direction, offsets), steps 1-3, pushed by hand
 *     with the motors off.</li>
 *     <li>Drive motor problems (Pedro's "forward" actually strafes or spins the robot), step 4, which drives
 *     slowly only while B is held.</li>
 * </ul>
 * Uses the exact same config as the tuner and autos ({@link Constants}), so a pass here means the tuner sees
 * the same thing. Controls: gamepad1 A = this step is done / next, X = redo this step, B hold = drive (step 4).
 */
@TeleOp(name = "Odometry Check", group = "Utilities")
public class OdometryCheck extends LinearOpMode {
    private static final double MIN_MOVE_IN = 6;        // less than this doesn't count as a push
    private static final double DRIVE_POWER = 0.25;
    private static final double DRIVE_LIMIT_IN = 15;

    private final List<String> results = new ArrayList<>();
    private Localizer localizer;
    private boolean lastA, lastX;

    @Override
    public void runOpMode() throws InterruptedException {
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        Mecanum drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);

        telemetry.addLine("Odometry Check. Put the robot on the floor with room to move ~1 tile.");
        telemetry.addLine("Steps 1-3: push by hand (motors off). Step 4: hold B to drive slowly.");
        telemetry.update();
        waitForStart();

        String forward = step("1/4  PUSH the robot straight FORWARD about 12 in (one tile half), then press A",
                () -> judgeForward(localizer.pose()));
        String left = step("2/4  PUSH the robot straight LEFT (sideways) about 12 in, then press A",
                () -> judgeLeft(localizer.pose()));
        String turn = step("3/4  TURN the robot in place 90° COUNTERCLOCKWISE (seen from above), then press A",
                () -> judgeTurn(localizer.pose()));
        results.add("Push forward: " + forward);
        results.add("Push left: " + left);
        results.add("Turn: " + turn);

        String drive = driveStep(drivetrain);
        results.add("Drive forward: " + drive);

        while (opModeIsActive()) {
            telemetry.addLine("=== RESULTS ===");
            for (String r : results) telemetry.addLine(r);
            telemetry.addLine();
            telemetry.addLine("Fix the first FAIL, reinstall, and run this again. All OK = run the Foresight Tuner.");
            telemetry.update();
            idle();
        }
    }

    private interface Judge { String verdict(); }

    /** Zeroes the pose, shows it live with the current verdict until A, and returns the verdict. X restarts. */
    private String step(String instruction, Judge judge) {
        localizer.setPose(Pose.zero());
        while (opModeIsActive()) {
            localizer.update();
            if (pressedX()) localizer.setPose(Pose.zero());
            String verdict = judge.verdict();
            showPose(instruction);
            telemetry.addData("Verdict", verdict);
            telemetry.addLine("A = done/next, X = zero and redo this step");
            telemetry.update();
            if (pressedA()) return verdict;
        }
        return "not finished";
    }

    private String driveStep(Mecanum drivetrain) {
        localizer.setPose(Pose.zero());
        String verdict = "not run";
        while (opModeIsActive()) {
            localizer.update();
            Pose pose = localizer.pose();
            double traveled = Math.hypot(pose.x(), pose.y());
            boolean drive = gamepad1.b && traveled < DRIVE_LIMIT_IN;
            if (drive) {
                drivetrain.drive(new DrivePowers(DRIVE_POWER, 0, 0), true);
            } else {
                drivetrain.stop(true);
            }
            if (pressedX()) localizer.setPose(Pose.zero());
            if (traveled >= MIN_MOVE_IN || Math.abs(Math.toDegrees(pose.heading())) > 20) {
                verdict = judgeDrive(pose);
            }
            showPose("4/4  HOLD B: the robot drives slowly forward (stops by itself after "
                    + (int) DRIVE_LIMIT_IN + " in). Watch which way it REALLY goes. Then press A.");
            telemetry.addData("Verdict", verdict);
            telemetry.addLine("Only trust this if steps 1-3 were OK.");
            telemetry.update();
            if (pressedA()) break;
        }
        drivetrain.stop(true);
        return verdict;
    }

    private String judgeForward(Pose p) {
        double x = p.x(), y = p.y();
        if (Math.hypot(x, y) < MIN_MOVE_IN) return "waiting for a push...";
        if (Math.abs(y) > Math.abs(x)) {
            return "FAIL: forward shows up in Y. The two pod cables are in each other's ports on the Pinpoint: swap the "
                    + "X and Y pod cables (the pod that rolls when you push forward goes in X). Then redo all steps.";
        }
        if (x < 0) {
            return "FAIL: x went NEGATIVE. In Constants.localizerConfig flip xPodDirection (FORWARD <-> REVERSED).";
        }
        return String.format(Locale.US, "OK (x %+.1f, y %+.1f). If you pushed 12 in, x should read about 12.", x, y);
    }

    private String judgeLeft(Pose p) {
        double x = p.x(), y = p.y();
        if (Math.hypot(x, y) < MIN_MOVE_IN) return "waiting for a push...";
        if (Math.abs(x) > Math.abs(y)) {
            return "FAIL: sideways shows up in X. The pod cables are swapped on the Pinpoint (see step 1).";
        }
        if (y < 0) {
            return "FAIL: y went NEGATIVE. In Constants.localizerConfig flip yPodDirection (FORWARD <-> REVERSED).";
        }
        return String.format(Locale.US, "OK (x %+.1f, y %+.1f)", x, y);
    }

    private String judgeTurn(Pose p) {
        double deg = Math.toDegrees(p.heading());
        // Pedro may report heading 0..360; turn 270 into -90
        if (deg > 180) deg -= 360;
        double drift = Math.hypot(p.x(), p.y());
        if (Math.abs(deg) < 30) return String.format(Locale.US, "waiting for a turn... (heading %.0f°)", deg);
        if (deg < 0) {
            return "FAIL: counterclockwise read as clockwise. The Pinpoint is upside down or its heading is reversed; "
                    + "check how it's mounted (label side up).";
        }
        if (drift > 3) {
            return String.format(Locale.US, "WARN: heading OK (%.0f°) but x/y moved %.1f in during an in-place turn. "
                    + "xPodOffset/yPodOffset are off (their signs most likely). Rerun the Pinpoint Tuner.", deg, drift);
        }
        return String.format(Locale.US, "OK (heading %.0f°, drift %.1f in)", deg, drift);
    }

    private String judgeDrive(Pose p) {
        double x = p.x(), y = p.y();
        double deg = Math.toDegrees(p.heading());
        if (deg > 180) deg -= 360;
        if (Math.abs(deg) > 20 && Math.hypot(x, y) < MIN_MOVE_IN) {
            return "FAIL: the robot SPINS instead of driving. One side's motors run backwards: flip the left (or right) "
                    + "pair of directions in Constants.drivetrainConfig.";
        }
        if (Math.abs(y) > Math.abs(x)) {
            return "FAIL: the robot STRAFES when told to go forward. Front-right and back-left (or front/back motor "
                    + "names) are mixed up: check RF/RB/LF/LB names match the ports, then the directions in "
                    + "Constants.drivetrainConfig.";
        }
        if (x < 0) {
            return "FAIL: the robot drives BACKWARD. Flip all four directions in Constants.drivetrainConfig.";
        }
        return String.format(Locale.US, "OK (x %+.1f, y %+.1f)", x, y);
    }

    private void showPose(String instruction) {
        Pose p = localizer.pose();
        telemetry.addLine(instruction);
        telemetry.addData("x (forward +)", "%.1f in", p.x());
        telemetry.addData("y (left +)", "%.1f in", p.y());
        telemetry.addData("heading (CCW +)", "%.0f°", Math.toDegrees(p.heading()));
    }

    private boolean pressedA() {
        boolean now = gamepad1.a, pressed = now && !lastA;
        lastA = now;
        return pressed;
    }

    private boolean pressedX() {
        boolean now = gamepad1.x, pressed = now && !lastX;
        lastX = now;
        return pressed;
    }
}
