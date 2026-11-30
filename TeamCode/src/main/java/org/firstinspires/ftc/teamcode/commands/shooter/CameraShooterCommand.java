package org.firstinspires.ftc.teamcode.commands.shooter;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Runs the shooter while held, with the speed picked from the Limelight's ty (how high the target is
 * in the image: the farther away, the lower). Bind with whenHeld.
 * <p>
 * Fill {@link #TABLE} on the field: park at a few distances (close, middle, far, plus a couple in
 * between), hold the normal shooter button, tune the speed with dpad until shots go in, then write
 * down the Limelight "ty" and "Shooter manual RPM" from telemetry as one row. Speeds between rows are
 * blended. Until the table has 2+ rows this just uses the manual speed.
 * <p>
 * With no target in view it keeps the last camera speed (or the manual one if it never saw one).
 */
public class CameraShooterCommand extends CommandBase {
    /** {ty in degrees, flywheel RPM}. Any order. Empty = not calibrated yet. */
    public static double[][] TABLE = {
            // {ty, rpm}, e.g. {12.0, 2200}, {3.0, 2800}, {-5.0, 3500},
    };

    private final Shooter shooter;
    private final Limelight limelight;
    private double lastRpm;

    public CameraShooterCommand(Shooter shooter, Limelight limelight) {
        this.shooter = shooter;
        this.limelight = limelight;
        // Only the shooter is required: the Limelight is just read
        addRequirements(shooter);
    }

    @Override
    public void initialize() {
        lastRpm = Shooter.TARGET_RPM;
        execute();
    }

    @Override
    public void execute() {
        if (TABLE.length < 2) {
            shooter.setTargetRpm(Shooter.TARGET_RPM, "camera (table empty, manual)");
        } else if (limelight.hasTarget()) {
            lastRpm = rpmForTy(limelight.getTy());
            shooter.setTargetRpm(lastRpm, String.format("camera ty %.1f", limelight.getTy()));
        } else {
            shooter.setTargetRpm(lastRpm, "camera (no target, holding)");
        }
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stop();
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    /** Straight-line blend between the two table rows around {@code ty}; flat past either end. */
    public static double rpmForTy(double ty) {
        double[][] rows = TABLE.clone();
        java.util.Arrays.sort(rows, (a, b) -> Double.compare(a[0], b[0]));
        if (ty <= rows[0][0]) return rows[0][1];
        if (ty >= rows[rows.length - 1][0]) return rows[rows.length - 1][1];
        for (int i = 1; i < rows.length; i++) {
            if (ty <= rows[i][0]) {
                double t = (ty - rows[i - 1][0]) / (rows[i][0] - rows[i - 1][0]);
                return rows[i - 1][1] + t * (rows[i][1] - rows[i - 1][1]);
            }
        }
        return rows[rows.length - 1][1];
    }
}
