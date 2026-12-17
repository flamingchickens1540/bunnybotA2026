package org.team1540.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.team1540.robot.MechanisimVisulizer.MechanismVisualizer;
import org.team1540.robot.commands.AutoScoreCommands;
import org.team1540.robot.controls.DriverControls;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;
import org.team1540.robot.subsystems.Intake.Intake;
import org.team1540.robot.subsystems.Superstructure;
import org.team1540.robot.subsystems.Wrist.Wrist;
import org.team1540.robot.subsystems.elevator.Elevator;

public class RobotContainer {
    DriverControls driverControls;
    Superstructure superstructure;

    Drivetrain drivetrain;
    MechanismVisualizer mechanismVisualizer;

    public RobotContainer(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        if (Constants.CURRENT_MODE == Constants.Mode.SIM) {
            this.mechanismVisualizer = new MechanismVisualizer(drivetrain);
        }
    }

    Arm arm;
    Elevator elevator;
    Intake intake;
    Wrist wrist;

    public RobotContainer() {
        drivetrain = Drivetrain.createReal();
        arm = Arm.createReal();
        elevator = Elevator.createReal();
        wrist = Wrist.createReal();
        intake = Intake.createReal();
        driverControls = new DriverControls(0);
        superstructure = new Superstructure(elevator, arm, wrist, intake);
        configureButtonBindings();
        configureAutoRoutines();

        if (Constants.CURRENT_MODE == Constants.Mode.SIM) {
            this.mechanismVisualizer = new MechanismVisualizer(drivetrain);
        }
    }

    private void configureButtonBindings() {

        driverControls.zeroAll.onTrue(superstructure.zeroAll());

        driverControls.intakeTipped.whileTrue(superstructure.intakeTipped());
        driverControls.intake.whileTrue(superstructure.intakeNormal());

        driverControls.dropTipped.whileTrue(superstructure.dropTipped());
        driverControls.drop.whileTrue(superstructure.dropNormal());

        driverControls.stowConeNormal.whileTrue(superstructure.stowConeNormal());
        driverControls.stow.whileTrue(superstructure.stow());
        driverControls.stowConeTipped.whileTrue(superstructure.stowConeTipped());

        driverControls.driveToAprilTag.whileTrue(AutoScoreCommands.alignAndScore(drivetrain));

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(driverControls.controller.getHID()));
        driverControls.zeroDriveOrientation.onTrue(Commands.runOnce(() -> drivetrain.zeroFieldOrientationManual()));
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

    public void updateSimulation() {
        mechanismVisualizer.update();
    }
}
