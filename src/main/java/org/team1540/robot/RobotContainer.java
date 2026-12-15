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

        driverControls.zeroAll.onTrue(superstructure.zeroAll());

        driverControls.intakeTipped.whileTrue(superstructure.goAndAct(Superstructure.SuperstructureState.INTAKE_TIPPED));
        driverControls.intake.whileTrue(superstructure.goAndAct(Superstructure.SuperstructureState.INTAKE));

        driverControls.drop.whileTrue(superstructure.goAndAct(Superstructure.SuperstructureState.DROP_NORMAL));
        driverControls.dropInverse.whileTrue(superstructure.goAndAct(Superstructure.SuperstructureState.DROP_INVERSE));

        driverControls.stowNormal.whileTrue(superstructure.goAndAct(Superstructure.SuperstructureState.STOW));

//        driverControls.outtakeTipped.whileTrue(superstructure
//
//
//        driverControls.outtake.whileTrue(superstructure
//                .outtakeAndStow(true)
//                .andThen(superstructure.goAndAct(Superstructure.SuperstructureState.STOW)));

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(driverControls.controller.getHID()));
        driverControls.zeroDriveOrientation.onTrue(Commands.runOnce(() -> drivetrain.zeroFieldOrientationManual()));
    }

    private void configureAutoRoutines() {}

    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
