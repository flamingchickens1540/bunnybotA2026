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
    /** The container for the robot. Contains subsystems, IO devices, and commands. */
    public RobotContainer() {
        arm = Arm.createReal();
        elevator = new Elevator();
        wrist = new Wrist();
        intake = Intake.createReal();
        driverControls = new DriverControls(0);
        superstructure = new Superstructure(elevator, arm, wrist, intake);
        configureButtonBindings();
        configureAutoRoutines();
    }

    private void configureButtonBindings() {

        //        driverControls.zeroArm.onTrue(arm.zeroMotorPosition(Rotation2d.kZero));
        //        driverControls.moveArmDown.whileTrue(arm.commandMoveRelative(Rotation2d.fromDegrees(30)));
        //        driverControls.moveArmUp.whileTrue(arm.commandMoveToPosition(Rotation2d.fromDegrees(-90)));
        //        driverControls.resetGoal.onTrue(arm.commandMoveToPosition(Rotation2d.fromDegrees(0)));
        //

        //        driverControls.zeroArm.onTrue(arm.zeroMotorPosition(Rotation2d.kZero)
        //                .alongWith(arm.commandMoveToPosition(Rotation2d.fromDegrees(0))));

        driverControls.zeroArm.onTrue(arm.performZeroingSequence());

        driverControls.intakeTipped.onTrue(superstructure.setGoal(Superstructure.SuperstructureState.INTAKE_TIPPED));

        driverControls.intakeInverse.onTrue(
                superstructure.setGoal(Superstructure.SuperstructureState.INTAKE_UPRIGHT_INVERTED));

        driverControls.moveArmUp.whileTrue(arm.commandMoveRelative(Rotation2d.fromDegrees(-5)));
        driverControls.moveArmDown.whileTrue(arm.commandMoveRelative(Rotation2d.fromDegrees(5)));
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
