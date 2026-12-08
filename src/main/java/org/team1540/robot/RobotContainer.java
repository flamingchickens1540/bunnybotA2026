package org.team1540.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import org.team1540.robot.controls.DriverControls;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Elevator.Elevator;
import org.team1540.robot.subsystems.Intake.Intake;
import org.team1540.robot.subsystems.Superstructure;
import org.team1540.robot.subsystems.Wrist.Wrist;

public class RobotContainer {
    DriverControls driverControls;
    Superstructure superstructure;
    Arm arm;
    Elevator elevator;
    Intake intake;
    Wrist wrist;
    Trigger x;

    public RobotContainer() {
        arm = Arm.createReal();
        elevator = new Elevator();
        wrist = Wrist.createReal();
        intake = Intake.createReal();
        driverControls = new DriverControls(0);
        superstructure = new Superstructure(elevator, arm, wrist, intake);
        configureButtonBindings();
        configureAutoRoutines();
    }

    private void configureButtonBindings() {
        driverControls.zeroArm.onTrue(arm.performZeroingSequence());
        driverControls.zeroIntake.onTrue(wrist.performZeroingSequence());
        //
        // driverControls.intakeTipped.onTrue(superstructure.setGoal(Superstructure.SuperstructureState.INTAKE_TIPPED));
        //
        //        driverControls.intakeInverse.onTrue(
        //                superstructure.setGoal(Superstructure.SuperstructureState.INTAKE_UPRIGHT_INVERTED));

        driverControls.intakeTipped.whileTrue(superstructure.doThing(Superstructure.SuperstructureState.INTAKE_TIPPED));

        driverControls.moveArmUp.whileTrue(arm.commandMoveRelative(Rotation2d.fromDegrees(5)));
        driverControls.moveArmDown.whileTrue(arm.commandMoveRelative(Rotation2d.fromDegrees(-5)));
    }

    private void configureAutoRoutines() {}

    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
