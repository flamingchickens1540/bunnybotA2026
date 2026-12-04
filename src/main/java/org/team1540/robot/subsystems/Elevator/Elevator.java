package org.team1540.robot.subsystems.Elevator;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

/**
 * Elevator subsystem. <b>Stub:</b> it has no hardware IO yet, and its commands only print a
 * placeholder message.
 */
public class Elevator {
    /**
     * Preset elevator heights used by the {@link org.team1540.robot.subsystems.Superstructure}.
     * Heights are in meters; the source writes them as inches × 0.0254.
     */
    public enum ElevatorState {
        // Stow States
        /** Fully lowered (0 m). */
        STOW(0),

        // Intake States
        /** Intaking a cone lying on its side (0 m). */
        INTAKE_TIPPED(0),
        /** Intaking a standing cone (15.5 in ≈ 0.394 m). */
        INTAKE_UPRIGHT(15.5 * 0.0254),
        /** Intaking a standing cone from the inverted side (3 in ≈ 0.076 m). */
        INTAKE_UPRIGHT_INVERTED(3 * 0.0254),

        // Score States
        /** Scoring a cone held normally (25 in ≈ 0.635 m). */
        SCORE_NORMAL(25 * 0.0254),
        /** Scoring a cone held inverted (30 in ≈ 0.762 m). */
        SCORE_INVERTED(30 * 0.0254);


        /** Target height, in meters. */
        public final double position;

        /**
         * Creates an elevator state.
         *
         * @param position target height, in meters
         */
        ElevatorState(double position) {
            this.position = position;
        }
    }

    /**
     * Creates a command that moves the elevator to a preset height. <b>Placeholder:</b> it
     * currently only prints {@code "Nada"}.
     *
     * @param elevatorState the preset to move to
     * @return the move command
     */
    public Command goToSetpoint(ElevatorState elevatorState) {
        return Commands.print("Nada");
    }
}
