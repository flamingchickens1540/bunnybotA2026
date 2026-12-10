package org.team1540.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.team1540.robot.controls.DriverControls;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Intake.Intake;
import org.team1540.robot.subsystems.Superstructure;
import org.team1540.robot.subsystems.Wrist.Wrist;
import org.team1540.robot.subsystems.elevator.Elevator;

public class RobotContainer {
    DriverControls driverControls;
    Superstructure superstructure;
    Arm arm;
    Elevator elevator;
    Intake intake;
    Wrist wrist;

    public RobotContainer() {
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
        driverControls.zero.onTrue(Commands.parallel(arm.performZeroingSequence(), wrist.performZeroingSequence()));

        driverControls.intakeStraight.whileTrue(wrist.commandMoveToPosition(Rotation2d.fromDegrees(0)));
        driverControls.intakeUp.whileTrue(wrist.commandMoveToPosition(Rotation2d.fromDegrees(90)));

        driverControls.moveArmStraight.whileTrue(arm.commandMoveToPosition(Rotation2d.fromDegrees(0)));
        driverControls.moveArmUp.whileTrue(arm.commandMoveToPosition(Rotation2d.fromDegrees(90)));

        driverControls.intakeTipped.onTrue(superstructure.doThing(Superstructure.SuperstructureState.INTAKE_TIPPED));
        //
        // driverControls.intakeTipped.onTrue(superstructure.setGoal(Superstructure.SuperstructureState.INTAKE_TIPPED));
        //
        //        driverControls.intakeInverse.onTrue(
        //                superstructure.setGoal(Superstructure.SuperstructureState.INTAKE_UPRIGHT_INVERTED));

    }

    private void configureAutoRoutines() {}

    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
