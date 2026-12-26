package org.firstinspires.ftc.teamcode.opmodes;

import com.seattlesolvers.solverslib.command.CommandOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;

/**
 * Main driver-controlled OpMode. On the Driver Station it is {@link MainTeleOpRed} and {@link MainTeleOpBlue}: change
 * things here, for both. Everything (subsystems, controls) lives in {@link Robot}; see {@link Robot#configureTeleOp} for the
 * button map.
 */
public abstract class MainTeleOp extends CommandOpMode {
    private final boolean red;
    private Robot robot;

    protected MainTeleOp(boolean red) {
        this.red = red;
    }

    @Override
    public void initialize() {
        Limelight.redAlliance = red; // here, not in the constructor: the other alliance's OpMode is constructed too
        robot = new Robot(hardwareMap, telemetry);
        robot.configureTeleOp(gamepad1, gamepad2);
    }

    /** Runs during INIT. */
    @Override
    public void initialize_loop() {
        showAlliance();
        if (Double.isNaN(AutonomousBase.headingAfterAuto())) {
            telemetry.addLine("Point the INTAKE AWAY FROM THE DRIVER before START: that becomes forward");
        } else {
            telemetry.addLine("Right after an auto: DON'T TURN THE ROBOT. Forward = away from the "
                    + (red ? "RED" : "BLUE") + " drivers");
        }
        telemetry.update();
    }

    /**
     * Runs once at START. Right after an auto the robot stands at any angle, so forward comes from the auto's heading and
     * the alliance. Otherwise forward = where the intake points right now. Needed every time: the Pinpoint keeps its heading
     * between OpModes (Pedro only recalibrates it at INIT), so without this, forward is an angle left from the last run.
     */
    @Override
    public void preRun() {
        double heading = AutonomousBase.headingAfterAuto();
        if (Double.isNaN(heading)) {
            robot.drivetrain.resetHeading();
        } else {
            robot.drivetrain.setHeading(driverHeading(heading, red));
        }
    }

    /**
     * Field heading -> heading as the driver sees it (0 = away from the driver), radians. The red drivers stand at the x = 0
     * wall (manual section 9.5), so away from them is +x = 0 degrees. For blue it is the other way.
     */
    static double driverHeading(double fieldHeading, boolean red) {
        return red ? fieldHeading : fieldHeading - Math.PI;
    }

    @Override
    public void run() {
        showAlliance();
        // Runs the command scheduler, which calls every subsystem's periodic() (that's where
        // telemetry lines are added and the Pedro follower is updated)
        super.run();
        telemetry.update();
    }

    private void showAlliance() {
        telemetry.addData("ALLIANCE", red ? "RED" : "BLUE");
    }
}
