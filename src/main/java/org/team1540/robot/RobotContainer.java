package org.team1540.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import org.team1540.robot.subsystems.elevator.Elevator;
import org.team1540.robot.subsystems.elevator.ElevatorIOTalonFX;

public class RobotContainer {
    private final ElevatorIOTalonFX elevatorIO = new ElevatorIOTalonFX();
    private final Elevator elevator = new Elevator(elevatorIO);
    private final CommandXboxController controller = new CommandXboxController(0);
    /** The container for the robot. Contains subsystems, IO devices, and commands. */
    public RobotContainer() {
        configureButtonBindings();
        configureAutoRoutines();
    }

    private void configureButtonBindings() {
        controller.a().whileTrue(elevator.goToSetpoint(Elevator.ElevatorState.SCORING));
        controller.b().whileTrue(elevator.goToSetpoint(Elevator.ElevatorState.STOW));
    }

    private void configureAutoRoutines() {}

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
