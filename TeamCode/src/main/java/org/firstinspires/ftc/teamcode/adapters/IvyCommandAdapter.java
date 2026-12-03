
package org.firstinspires.ftc.teamcode.adapters;

import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.commands.Commands;

import com.seattlesolvers.solverslib.command.CommandBase;

public class IvyCommandAdapter {

    public static AdaptedCommand fromSolversLib(CommandBase command) {
        AdaptedCommand com =  new AdaptedCommand(command);
        return com;
    }

    public static class AdaptedCommand extends CommandBuilder {

        private AdaptedCommand(CommandBase command) {

            setStart(() -> command.initialize());
            setExecute(() -> command.execute());
            setDone(() -> command.isFinished());

            setEnd(endCondition ->
                    command.end(endCondition != EndCondition.NATURALLY)
            );
        }

        public CommandBuilder timeout(double seconds) {

            if (seconds <= 0 ||
                    Double.isNaN(seconds) ||
                    Double.isInfinite(seconds)) {

                throw new IllegalArgumentException(
                        "Timeout must be greater than zero"
                );
            }

            return raceWith(Commands.waitMs(seconds * 1000));
        }
    }
}
