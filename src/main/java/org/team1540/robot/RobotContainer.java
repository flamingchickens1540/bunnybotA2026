package org.team1540.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import org.team1540.robot.controls.DriverControls;
import org.team1540.robot.subsystems.Arm.Arm;

public class RobotContainer {
    DriverControls driverControls;

    Arm arm;
    Trigger x;
    /** The container for the robot. Contains subsystems, IO devices, and commands. */
    public RobotContainer() {
        arm = Arm.createReal();
        driverControls = new DriverControls(0);
        configureButtonBindings();
        configureAutoRoutines();
    }

    private void configureButtonBindings() {

        driverControls.zeroArm.onTrue(arm.zeroMotorPosition(Rotation2d.kZero));
        driverControls.moveArmDown.onTrue(arm.commandMoveRelative(Rotation2d.fromDegrees(30)));
        driverControls.moveArmUp.onTrue(arm.commandMoveRelative(Rotation2d.fromDegrees(-30)));
        driverControls.resetGoal.onTrue(arm.commandMoveToPosition(Rotation2d.fromDegrees(0)));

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
