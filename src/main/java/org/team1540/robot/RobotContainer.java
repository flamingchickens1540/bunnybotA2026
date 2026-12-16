package org.team1540.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.team1540.robot.MechanisimVisulizer.MechanismVisualizer;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;

public class RobotContainer {

    private final Drivetrain drivetrain;
    private final MechanismVisualizer mechanismVisualizer;

    public RobotContainer(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        configureButtonBindings();
        configureAutoRoutines();

        mechanismVisualizer = Constants.CURRENT_MODE == Constants.Mode.SIM ? new MechanismVisualizer(drivetrain) : null;
    }

    private void configureButtonBindings() {}

    private void configureAutoRoutines() {}

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return Commands.none();
    }

    public void updateSimulation() {
        mechanismVisualizer.update();
    }
}
