package org.team1540.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.team1540.robot.MechanisimVisulizer.MechanismVisualizer;
import org.team1540.robot.commands.AutoAlignCommands;
import org.team1540.robot.controls.DriverControls;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;
import org.team1540.robot.subsystems.Intake.Intake;
import org.team1540.robot.subsystems.Superstructure;
import org.team1540.robot.subsystems.Vision.Vision;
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
    Vision vision;

    public RobotContainer() {
        drivetrain = Drivetrain.createReal();
        arm = Arm.createReal();
        elevator = Elevator.createReal();
        wrist = Wrist.createReal();
        intake = Intake.createReal();
        driverControls = new DriverControls(0);
        superstructure = new Superstructure(elevator, arm, wrist, intake);
        vision = Vision.createVisionReal();

        if (Constants.CURRENT_MODE == Constants.Mode.SIM) {
            this.mechanismVisualizer = new MechanismVisualizer(drivetrain);
        }

        configureButtonBindings();
        configureAutoRoutines();
    }

    private void configureButtonBindings() {

        driverControls.zeroAll.onTrue(superstructure.zeroAll());

        driverControls.intakeTipped.onTrue(superstructure.intakeTipped());
        driverControls.intake.onTrue(superstructure.intakeNormal());

        driverControls.dropTipped.onTrue(superstructure.dropTipped());
        driverControls.drop.onTrue(superstructure.dropNormal());

        driverControls.stowConeNormal.onTrue(superstructure.stowConeNormal());
        driverControls.stow.onTrue(superstructure.stow());
        driverControls.stowConeTipped.onTrue(superstructure.stowConeTipped());

        driverControls.driveToAprilTag.whileTrue(AutoAlignCommands.alignToScorePose(drivetrain));

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(driverControls.controller.getHID()));
        // TODO need to reset to filed position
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
