package org.team1540.robot.subsystems.Intake;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

/**
 * Intake subsystem, which grabs and releases cones. <b>Stub:</b> it has no hardware IO yet.
 */
public class Intake {
    /**
     * Reports whether the intake is holding a cone.
     *
     * <p><b>Placeholder:</b> it currently returns a <i>random</i> value (about 50% {@code true}) to
     * exercise the {@link org.team1540.robot.subsystems.Superstructure} logic. Replace it with a
     * real sensor reading before competition.
     *
     * @return {@code true} if a cone is detected
     */
    public boolean hasCone() {
        double a = Math.random() * 4;
        return a > 2;
    }

    /**
     * Creates a command that runs the intake to pick up a game piece. <b>Placeholder:</b> it
     * currently only prints {@code "Nada"}.
     *
     * @return the intake command
     */
    public Command intakeCommand() {
        return Commands.print("Nada");
    }

    /**
     * Creates a command to hold while ejecting a game piece. <b>Placeholder:</b> it currently only
     * prints {@code "Nada"}.
     *
     * @return the outtake command
     */
    public Command outtakeCommand() {
        return Commands.print("Nada");
    }
}
