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

public class RobotContainer {
    DriverControls driverControls;
    Superstructure superstructure;

    Drivetrain drivetrain;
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
    }

    private void configureButtonBindings() {
        driverControls.zeroElevator.onTrue(elevator.performZeroOperation());
        driverControls.zeroArm.onTrue(arm.performZeroingSequence());
        driverControls.zeroWrist.onTrue(wrist.performZeroingSequence());
        driverControls.zeroAll.onTrue(Commands.parallel(
                Commands.sequence(arm.performZeroingSequence(), wrist.performZeroingSequence()),
                elevator.performZeroOperation()));

        driverControls.intakeTipped.whileTrue(superstructure.doThing(Superstructure.SuperstructureState.INTAKE_TIPPED));
        driverControls.intakeUp.whileTrue(superstructure.doThing(Superstructure.SuperstructureState.INTAKE_UP));
        driverControls.drop.whileTrue(superstructure.doThing(Superstructure.SuperstructureState.DROP_NORMAL));

        driverControls.moveElevUp.onTrue(elevator.commandMoveRelative(0.10));
        driverControls.moveElevDown.onTrue(elevator.commandMoveRelative(-0.10));

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(driverControls.controller.getHID()));
        driverControls.zeroDriveOrientation.onTrue(Commands.runOnce(() -> drivetrain.zeroFieldOrientation()));
    }

    private void configureAutoRoutines() {}

    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
