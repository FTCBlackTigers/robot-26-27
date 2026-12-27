package org.firstinspires.ftc.teamcode.commands.automations;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Funnel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Shooter, funnel and intake in reverse while the button is held.
 * For a jam or the wrong ball. Cancels a running one-button shot.
 */
public class EjectAll extends CommandBase {
    private final Intake intake;
    private final Funnel funnel;
    private final Shooter shooter;

    public EjectAll(Intake intake, Funnel funnel, Shooter shooter) {
        this.intake = intake;
        this.funnel = funnel;
        this.shooter = shooter;
        addRequirements(intake, funnel, shooter);
    }

    @Override
    public void initialize() {
        intake.outtake(); // same way as driver RB (Kobi, 2026-12-27, after trying it inward on the robot)
        funnel.transfer_out();
        shooter.reverse();
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
        funnel.stop();
        shooter.stop();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
