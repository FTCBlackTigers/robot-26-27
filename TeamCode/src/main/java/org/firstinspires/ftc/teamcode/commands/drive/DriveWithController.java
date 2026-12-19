package org.firstinspires.ftc.teamcode.commands.drive;

import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

/**
 * Field-centric driving from a gamepad: stick up always drives away from the driver, whichever way the robot faces.
 * "Away" is where the robot's front (the intake) pointed at START, or at the last heading reset (driver dpad up).
 * Driver Y switches to robot-centric and back. The drivetrain's default command in TeleOp, so it runs
 * whenever no other command (e.g. AimAtTarget) is using the drivetrain.
 */
public class DriveWithController extends CommandBase {
    private final Drivetrain drivetrain;
    private final GamepadEx controller;

    public DriveWithController(Drivetrain drivetrain, GamepadEx controller) {
        this.drivetrain = drivetrain;
        this.controller = controller;
        addRequirements(drivetrain);
    }

    @Override
    public void execute() {
        // Pedro wants +forward, +left, +counterclockwise. GamepadEx.getLeftY() is already +up
        // (SolversLib negates left_stick_y for you), so it is NOT negated here. getLeftX()/getRightX()
        // are +right, so those two ARE negated. Flipping any of these signs inverts that stick.
        drivetrain.drive(
                controller.getLeftY(),
                -controller.getLeftX(),
                -controller.getRightX()
        );
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.stop();
    }
    @Override
    public boolean isFinished() {
    return false;
    }
}
