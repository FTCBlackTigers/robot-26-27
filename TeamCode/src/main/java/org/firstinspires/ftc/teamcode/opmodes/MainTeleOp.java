package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.util.ElapsedTime;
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
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double slowestLoopMs = 0;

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
        telemetry.update();
    }

    @Override
    public void preRun() {
        gamepad2.resetEdgeDetection(); // a Y press during INIT must not move the arm at START
        loopTimer.reset();
    }

    @Override
    public void run() {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        slowestLoopMs = Math.max(slowestLoopMs, loopMs);
        showAlliance();
        // Runs the command scheduler, which calls every subsystem's periodic() (that's where
        // telemetry lines are added and the Pedro follower is updated)
        super.run();
        // Buttons react late when this is high
        telemetry.addData("Loop", "%.0f ms, slowest %.0f ms", loopMs, slowestLoopMs);
        telemetry.update();
    }

    private void showAlliance() {
        telemetry.addData("ALLIANCE", red ? "RED" : "BLUE");
    }
}
