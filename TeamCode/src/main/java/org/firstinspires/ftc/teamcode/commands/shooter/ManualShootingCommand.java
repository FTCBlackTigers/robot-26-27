package org.firstinspires.ftc.teamcode.commands.shooter;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

public class ManualShootingCommand extends CommandBase {
    private final Shooter shooter;


    public ManualShootingCommand(Shooter shooter)
    {
        this.shooter = shooter;
        addRequirements(shooter);
    }


    @Override
    public void initialize() {
        shooter.spinUp();
    }

    // Runs once when the command ends or is interrupted (button released)
    @Override
    public void end(boolean interrupted) {
        shooter.stop();
    }
}
