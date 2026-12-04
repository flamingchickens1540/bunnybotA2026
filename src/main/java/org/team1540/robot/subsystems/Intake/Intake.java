package org.team1540.robot.subsystems.Intake;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class Intake {
    public boolean hasCone() {
        double a = Math.random() * 4;
        return a > 2;
    }

    public Command intakeCommand() {
        return Commands.print("Nada");
    }

    // hold command to eject a game piece
    public Command outtakeCommand() {
        return Commands.print("Nada");
    }
}
