package org.team1540.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.team1540.robot.controls.DriverControls;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;
import org.team1540.robot.subsystems.Intake.Intake;
import org.team1540.robot.subsystems.Superstructure;
import org.team1540.robot.subsystems.Wrist.Wrist;
import org.team1540.robot.subsystems.elevator.Elevator;

/**
 * Creates every subsystem and connects driver inputs to commands. Change button bindings in
 * {@link #configureButtonBindings()} and autos in {@link #configureAutoRoutines()}.
 */
public class RobotContainer {
    DriverControls driverControls;
    Superstructure superstructure;

    Drivetrain drivetrain;
    Arm arm;
    Elevator elevator;
    Intake intake;
    Wrist wrist;

    /** Creates the real-hardware subsystems and the driver controller on port 0, then sets up bindings. */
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
    }

    /**
     * Binds driver controls. Superstructure presets run while their button is held. Releasing the
     * button leaves the mechanisms where they are and the intake at its hold voltage. The drivetrain
     * drives field-relative from the sticks by default.
     */
    private void configureButtonBindings() {

        driverControls.zeroAll.onTrue(superstructure.zeroAll());

        driverControls.intakeTipped.whileTrue(superstructure.doThing(Superstructure.SuperstructureState.INTAKE_TIPPED));
        driverControls.intake.whileTrue(superstructure.doThing(Superstructure.SuperstructureState.INTAKE));

        driverControls.drop.whileTrue(superstructure.doThing(Superstructure.SuperstructureState.DROP_NORMAL));
        driverControls.dropInverse.whileTrue(superstructure.doThing(Superstructure.SuperstructureState.DROP_INVERSE));

        driverControls.stowNormal.whileTrue(superstructure.doThing(Superstructure.SuperstructureState.STOW));

        driverControls.outtakeTipped.whileTrue(intake.outtakeTippedCommand());
        driverControls.outtake.whileTrue(intake.outtakeCommand());

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(driverControls.controller.getHID()));
        driverControls.zeroDriveOrientation.onTrue(Commands.runOnce(() -> drivetrain.zeroFieldOrientationManual()));
    }

    /** Sets up autonomous routines. Empty for now. */
    private void configureAutoRoutines() {}

    /** @return the command to run in autonomous. Currently does nothing. */
    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
