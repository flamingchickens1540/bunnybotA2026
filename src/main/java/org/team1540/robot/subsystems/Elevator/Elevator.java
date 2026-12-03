package org.team1540.robot.subsystems.Elevator;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class Elevator {
    public enum ElevatorState {
        STOW(0),
        INTAKE_TIPPED(0),
        INTAKE_UPRIGHT(15.5 * 0.0254),
        INTAKE_UPRIGHT_INVERTED(16 * 0.0254),

        DROP_SCORING_MIN(0.5),
        ARM_SCORING_MIN(0.75),
        INVERSE_SCORING_MIN(1);

        private final double position;

        ElevatorState(double position) {
            this.position = position;
        }
    }
    public Command goToSetpoint(ElevatorState elevatorState) {
        return Commands.print("Nada");
    }
}
