package org.firstinspires.ftc.teamcode.commands.shooter;

import com.seattlesolvers.solverslib.command.CommandBase;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.function.DoubleSupplier;

/**
 * Runs the shooter while the button is held (bind with whenHeld) and stops it on release.
 * The RPM is read when the button is pressed (not when the binding is created). If it is not a
 * usable number (no tag seen, distance table not calibrated yet) it falls back to the manual speed.
 * Never finishes on its own, so don't put it in an Ivy sequential (autos use AutoActions.shoot()).
 */
public class ShooterCommand extends CommandBase {
    private final Shooter shooter;
    private final DoubleSupplier shootingRpm;

    public ShooterCommand(Shooter shooter, DoubleSupplier shootingRpm)
    {
        this.shooter = shooter;
        this.shootingRpm = shootingRpm;
        addRequirements(shooter);
    }


    @Override
    public void initialize() {
        double rpm = shootingRpm.getAsDouble();
        if (Double.isFinite(rpm) && rpm > 0) {
            shooter.setShootingRPM(rpm);
        } else {
            shooter.spinUp();
        }
    }

    // Runs once when the command ends or is interrupted (button released)
    @Override
    public void end(boolean interrupted) {
        shooter.stop();
    }
}
