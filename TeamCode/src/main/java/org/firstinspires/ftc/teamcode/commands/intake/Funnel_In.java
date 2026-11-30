
package org.firstinspires.ftc.teamcode.commands.intake;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Funnel;

/** Runs the funnel toward the shooter while the button is held (bind with whenHeld). */
public class Funnel_In extends CommandBase {

    private final Funnel funnel;

    public Funnel_In(Funnel funnel) {
        this.funnel = funnel;
        addRequirements(funnel);
    }

    @Override
    public void initialize() {
        funnel.transfer();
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
