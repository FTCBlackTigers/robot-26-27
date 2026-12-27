package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Limelight 3A camera, using the driver built into the FTC SDK (no extra library needed).
 * <p>
 * Setup: plug the Limelight into the Control Hub's blue USB 3.0 port, then in the Driver Station go to
 * Configure Robot, press Scan, and name the new Ethernet Device {@value #DEVICE_NAME}. Pipelines
 * (AprilTags, color, neural nets) are built in the Limelight web UI: plug the Limelight into a laptop
 * by USB and open http://limelight.local:5801 (docs.limelightvision.io, Limelight 3A Quick-Start).
 * Use the "Limelight Test" OpMode to check it on the robot.
 * <p>
 * If the Limelight isn't in the configuration, this subsystem stays inactive instead of crashing
 * the OpMode: {@link #isConnected()} is false and every getter reports "no target".
 */
public class Limelight extends SubsystemBase {
    public static final String DEVICE_NAME = "limelight";
    public static int DEFAULT_PIPELINE = 0;
    /**
     * Results older than this (ms) don't count. The SDK keeps handing back the last result forever, so
     * without this a frozen or unplugged camera would look like a target that never moves, and
     * AimAtTarget would keep turning. A healthy Limelight is ~10-30 ms old.
     */
    public static long MAX_RESULT_AGE_MS = 100;
    /**
     * How many degrees Pedro's field axes are turned from the Limelight's (counterclockwise). The
     * Limelight's field map has (0, 0) in the middle of the field, Pedro has it in a corner (0-144 in),
     * and the axes may point different ways. 90 is Pedro's own FTC conversion. Check it once on the
     * field: Limelight Test shows the right value when the robot faces Pedro's 0°.
     */
    public static double FIELD_ROTATION_DEG = 90;

    // BioBuzz tags (SDK AprilTagGameDatabase): red scoring 30-33, red audience 34-37, blue audience 38-41, blue scoring 42-45
    private static final int FIRST_RED_TAG = 30;
    private static final int FIRST_BLUE_TAG = 38;
    private static final int TAGS_PER_FACE = 4;
    private static final double IN_LINE_DEG = 15; // two faces closer together than this count as one behind the other

    /** Whose goal to shoot at. Set by the OpMode: Main TeleOp RED / BLUE, or the auto. */
    public static boolean redAlliance = false;

    private final Limelight3A limelight; // null when not configured
    private final Telemetry telemetry;
    private LLResult latest;
    private List<LLResultTypes.FiducialResult> goalTags = new ArrayList<>(); // also once per loop
    private boolean hasTarget; // decided once per loop in periodic(), so every getter agrees

    public Limelight(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        limelight = hardwareMap.tryGet(Limelight3A.class, DEVICE_NAME);
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(DEFAULT_PIPELINE);
            // getLatestResult() returns nothing useful until start() is called
            limelight.start();
        }
    }

    /** True when the Limelight is configured and answering. */
    public boolean isConnected() {
        return limelight != null && limelight.isConnected();
    }

    /** True when the current pipeline sees a target and the result is fresh. */
    public boolean hasTarget() {
        return hasTarget;
    }

    /** How old the latest result is in ms (-1 before the first one). */
    public long getResultAgeMs() {
        return latest != null ? latest.getStaleness() : -1;
    }

    /** Horizontal angle to the target in degrees (0 when there is no target). */
    public double getTx() {
        return hasTarget() ? latest.getTx() : 0;
    }

    /** Vertical angle to the target in degrees (0 when there is no target). */
    public double getTy() {
        return hasTarget() ? latest.getTy() : 0;
    }

    /** Target area, % of the image (0 when there is no target). */
    public double getTa() {
        return hasTarget() ? latest.getTa() : 0;
    }

    /** AprilTags seen by an AprilTag pipeline. Each has getFiducialId(), getTargetXDegrees(), ... */
    public List<LLResultTypes.FiducialResult> getAprilTags() {
        return hasTarget() ? latest.getFiducialResults() : Collections.<LLResultTypes.FiducialResult>emptyList();
    }

    /** The tags of the hive face we're shooting at (our alliance's, see {@link #chooseFace}). Empty when none is in view. */
    public List<LLResultTypes.FiducialResult> getGoalTags() {
        return goalTags;
    }

    /** True when our alliance's goal is in view. */
    public boolean hasGoal() {
        return !goalTags.isEmpty();
    }

    /**
     * Which of our two baskets is in view, as its first tag ID (red 30 or 34, blue 38 or 42), or -1. Use it to tell the baskets apart,
     * not to tell which side they are on: on our practice field red 30-33 is on the audience side (video 2026-12-27), in the manual 34-37.
     */
    public int getGoalFace() {
        return goalTags.isEmpty() ? -1 : FIRST_RED_TAG + (goalTags.get(0).getFiducialId() - FIRST_RED_TAG) / TAGS_PER_FACE * TAGS_PER_FACE;
    }

    /**
     * Horizontal angle in degrees to the middle of the goal's visible tags (0 when there is none).
     * A hive face has four tags side by side, so this aims between them instead of at whichever looks bigger.
     */
    public double getAimTx() {
        if (goalTags.isEmpty()) return 0;

        double sum = 0;
        for (LLResultTypes.FiducialResult tag : goalTags) {
            sum += tag.getTargetXDegrees();
        }
        return sum / goalTags.size();
    }

    /**
     * Which hive face to shoot at. Our alliance has two, on the two baskets of its seesaw, and both can be in view.
     * Nearly in line (from the front or back of the field): the nearer one, which is the one with bigger tags.
     * Apart (from the side): the one closest to the middle of the picture, because the shooter points where the robot points.
     * @return the face's first tag ID (30, 34, 38 or 42), or -1 when none of ours is in view
     */
    static int chooseFace(int[] ids, double[] tx, double[] area, boolean red) {
        int first = red ? FIRST_RED_TAG : FIRST_BLUE_TAG;
        int second = first + TAGS_PER_FACE;
        double tx1 = faceAverage(ids, tx, first), tx2 = faceAverage(ids, tx, second);
        if (Double.isNaN(tx1)) return Double.isNaN(tx2) ? -1 : second;
        if (Double.isNaN(tx2)) return first;

        if (Math.abs(tx1 - tx2) < IN_LINE_DEG) {
            return faceAverage(ids, area, first) >= faceAverage(ids, area, second) ? first : second;
        }
        return Math.abs(tx1) <= Math.abs(tx2) ? first : second;
    }

    /** Average of {@code values} over the face's visible tags, NaN when none is visible. */
    private static double faceAverage(int[] ids, double[] values, int face) {
        double sum = 0;
        int count = 0;
        for (int i = 0; i < ids.length; i++) {
            if (ids[i] >= face && ids[i] < face + TAGS_PER_FACE) {
                sum += values[i];
                count++;
            }
        }
        return count > 0 ? sum / count : Double.NaN;
    }

    private void updateGoalTags() {
        List<LLResultTypes.FiducialResult> tags = getAprilTags();
        int[] ids = new int[tags.size()];
        double[] tx = new double[tags.size()];
        double[] area = new double[tags.size()];
        for (int i = 0; i < ids.length; i++) {
            ids[i] = tags.get(i).getFiducialId();
            tx[i] = tags.get(i).getTargetXDegrees();
            area[i] = tags.get(i).getTargetArea();
        }
        int face = chooseFace(ids, tx, area, redAlliance);

        goalTags = new ArrayList<>();
        for (LLResultTypes.FiducialResult tag : tags) {
            if (face != -1 && tag.getFiducialId() >= face && tag.getFiducialId() < face + TAGS_PER_FACE) goalTags.add(tag);
        }
    }

    /** Call every loop: X = blue, B = red. Shows the choice on telemetry. */
    public static void chooseAlliance(Gamepad gamepad, Telemetry telemetry) {
        // START + B is how a controller becomes gamepad2, so it must not pick red
        if (!gamepad.start) {
            if (gamepad.x) redAlliance = false;
            if (gamepad.b) redAlliance = true;
        }
        telemetry.addData("ALLIANCE (gamepad1 X = blue, B = red)", redAlliance ? "RED" : "BLUE");
    }

    /** ID of the first AprilTag seen, or -1 when none. */
    public int getAprilTagId() {
        List<LLResultTypes.FiducialResult> tags = getAprilTags();
        return tags.isEmpty() ? -1 : tags.get(0).getFiducialId();
    }

    /**
     * Straight-line distance from the camera to the goal in inches: the average of its visible tags,
     * like {@link #getAimTx()}. -1 when there is none.
     * Needs "Full 3D" on and the right tag size in the pipeline (Limelight web UI); without them the
     * tags have no 3D position (all zeros) and are skipped.
     */
    public double getDistanceFromTarget() {
        double sum = 0;
        int count = 0;
        for (LLResultTypes.FiducialResult tag : goalTags) {
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) continue;
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            double distance = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (distance > 0) {
                sum += distance;
                count++;
            }
        }
        return count > 0 ? sum / count : -1;
    }

    /**
     * Raw robot pose from AprilTags (MegaTag1) in the Limelight's field coordinates (meters, (0, 0) in
     * the middle of the field), or null with no target. Autos want {@link #getPedroPose()} instead.
     */
    public Pose3D getBotpose() {
        return hasTarget() ? latest.getBotpose() : null;
    }

    /**
     * Where the robot is in Pedro coordinates (inches, heading in radians), from the AprilTags
     * (MegaTag1), or null when no tag from the field map is in view.
     * Needs the season's field map and the camera's position on the robot set in the Limelight web
     * UI (Robot space settings), so the pose is the robot's center, not the camera's.
     * The camera's heading is much rougher than the Pinpoint's: RelocalizeFromCamera only uses x and y.
     */
    public Pose getPedroPose() {
        if (!hasTarget() || latest.getBotposeTagCount() == 0) return null;

        Pose3D botpose = latest.getBotpose();
        Position position = botpose.getPosition().toUnit(DistanceUnit.INCH);
        double rotation = Math.toRadians(FIELD_ROTATION_DEG);
        double cos = Math.cos(rotation), sin = Math.sin(rotation);
        // Turn the axes, then move (0, 0) from the middle of the field to Pedro's corner
        return new Pose(
                position.x * cos - position.y * sin + 72,
                position.x * sin + position.y * cos + 72,
                botpose.getOrientation().getYaw(AngleUnit.RADIANS) + rotation);
    }

    /** Feeds the robot heading (degrees) to the Limelight for MegaTag2 localization. */
    public void updateRobotYaw(double yawDegrees) {
        if (limelight != null) limelight.updateRobotOrientation(yawDegrees);
    }

    public void switchPipeline(int index) {
        if (limelight != null) limelight.pipelineSwitch(index);
    }

    public int getPipelineIndex() {
        return latest != null ? latest.getPipelineIndex() : -1;
    }

    public void stop() {
        if (limelight != null) limelight.stop();
    }

    @Override
    public void periodic() {
        if (limelight != null)
            latest = limelight.getLatestResult();
        hasTarget = latest != null && latest.isValid() && latest.getStaleness() <= MAX_RESULT_AGE_MS;
        updateGoalTags();

        if (!isConnected()) {
            telemetry.addData("Limelight", "not connected");
        } else if (!hasTarget()) {
            telemetry.addData("Limelight", "no target");
        } else {
            telemetry.addData("Limelight", "tx %.1f°  ty %.1f°  tag %d", getTx(), getTy(), getAprilTagId());
            telemetry.addData("Goal", "%s  %s", redAlliance ? "RED" : "BLUE",
                    hasGoal() ? "tags " + goalTags.get(0).getFiducialId() + " (" + goalTags.size() + " seen)" : "not in view");
            double distance = getDistanceFromTarget();
            telemetry.addData("Goal distance", distance > 0
                    ? String.format("%.1f in", distance)
                    : hasGoal() ? "none (turn on Full 3D in the pipeline)" : "none");
        }
    }
}
