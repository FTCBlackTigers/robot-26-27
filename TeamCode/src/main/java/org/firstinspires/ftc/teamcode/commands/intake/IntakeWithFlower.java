package org.firstinspires.ftc.teamcode.commands.intake;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * The intake's default command in TeleOp (mentor request 2026-12-26): flower arm down (OPEN, 1.0) = intake runs, arm up = intake off.
 * Driver RB / LB and eject take over while held. Off while the flywheel runs, because shots use only the funnel.
 */
public class IntakeWithFlower extends CommandBase {
    private final Intake intake;
    private final Flower flower;
    private final Shooter shooter;

    public IntakeWithFlower(Intake intake, Flower flower, Shooter shooter) {
        this.intake = intake;
        this.flower = flower;
        this.shooter = shooter;
        addRequirements(intake);
    }

    @Override
    public void execute() {
        if (flower.isOpen() && shooter.getTargetRpm() == 0) intake.intake();
        else intake.stop();
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
    }
}
