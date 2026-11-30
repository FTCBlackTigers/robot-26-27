package org.firstinspires.ftc.teamcode.commands.intake;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Funnel;

/** Runs the funnel in reverse while the button is held (bind with whenHeld). */
public class Funnel_Out extends CommandBase {
    private final Funnel funnel;

    public Funnel_Out(Funnel funnel) {
        this.funnel = funnel;
        addRequirements(funnel); // only one command can use the funnel at a time
    }

    // Runs once when the command starts
    @Override
    public void initialize() {
        funnel.transfer_out();
    }

    // Runs once when the command ends or is interrupted (button released)
    @Override
    public void end(boolean interrupted) {
        funnel.stop();
    }
    @Override
    public boolean isFinished() {
    return false;
    }
}
