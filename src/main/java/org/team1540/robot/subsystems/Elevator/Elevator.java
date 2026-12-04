package org.team1540.robot.subsystems.Elevator;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class Elevator {
    public enum ElevatorState {
        // Stow State
        STOW(0),

        // Intake State
        INTAKE_TIPPED(0),
        INTAKE_UPRIGHT(15.5 * 0.0254),
        INTAKE_UPRIGHT_INVERTED(3 * 0.0254),

        // Score State
        SCORE_NORMAL(25 * 0.0254),
        SCORE_INVERTED(30 * 0.0254);


        public final double position;

        ElevatorState(double position) {
            this.position = position;
        }
    }

    public Command goToSetpoint(ElevatorState elevatorState) {
        return Commands.print("Nada");
    }
}
