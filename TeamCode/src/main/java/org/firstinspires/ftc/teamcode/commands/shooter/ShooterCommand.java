package org.firstinspires.ftc.teamcode.commands.shooter;

import com.seattlesolvers.solverslib.command.CommandBase;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.function.DoubleSupplier;

/**
 * Runs the shooter while the button is held (bind with whenHeld) and stops it on release.
 * The RPM is read every loop, so it follows the distance while the robot moves. When it stops being a
 * usable number (tag out of view) the last good one is kept; before the first good one it uses the
 * manual speed (also while shootingCalc's table is empty).
 * Never finishes on its own, so don't put it in an Ivy sequential (autos use AutoActions.shoot()).
 */
public class ShooterCommand extends CommandBase {
    private final Shooter shooter;
    private final DoubleSupplier shootingRpm;
    private double lastRpm = Double.NaN; // NaN = no usable speed yet

    public ShooterCommand(Shooter shooter, DoubleSupplier shootingRpm)
    {
        this.shooter = shooter;
        this.shootingRpm = shootingRpm;
        addRequirements(shooter);
    }


    @Override
    public void initialize() {
        lastRpm = Double.NaN; // a speed from an earlier press may be for another spot
    }

    @Override
    public void execute() {
        double rpm = shootingRpm.getAsDouble();
        boolean usable = Double.isFinite(rpm) && rpm > 0;
        if (usable) lastRpm = rpm;

        if (Double.isNaN(lastRpm)) {
            shooter.spinUp();
        } else {
            shooter.setTargetRpm(lastRpm, usable ? "distance" : "distance (no tag, last speed)");
        }
    }

    // Runs once when the command ends or is interrupted (button released)
    @Override
    public void end(boolean interrupted) {
        shooter.stop();
    }
}
