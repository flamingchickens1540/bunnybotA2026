package org.team1540.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.team1540.robot.MechanisimVisulizer.MechanismVisualizer;
import org.team1540.robot.commands.AutoAlignCommands;
import org.team1540.robot.controls.CopilotControls;
import org.team1540.robot.controls.DriverControls;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Drivetrain.Drivetrain;
import org.team1540.robot.subsystems.Intake.Intake;
import org.team1540.robot.subsystems.Intake.Intake.IntakeState;
import org.team1540.robot.subsystems.LEDs.LEDs;
import org.team1540.robot.subsystems.LEDs.LEDs.LEDState;
import org.team1540.robot.subsystems.Superstructure;
import org.team1540.robot.subsystems.Vision.Vision;
import org.team1540.robot.subsystems.Wrist.Wrist;
import org.team1540.robot.subsystems.elevator.Elevator;

public class RobotContainer {
    DriverControls driverControls;
    CopilotControls copilotControls;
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
    LEDs leds;

    public RobotContainer() {
        drivetrain = Drivetrain.createReal();
        arm = Arm.createReal();
        elevator = Elevator.createReal();
        wrist = Wrist.createReal();
        intake = Intake.createReal();
        driverControls = new DriverControls(0);
        copilotControls = new CopilotControls(1);
        superstructure = new Superstructure(elevator, arm, wrist, intake);
        vision = Vision.createVisionReal();
        leds = new LEDs();
        configureLEDs();
        configureButtonBindings();
        configureAutoRoutines();

        if (Constants.CURRENT_MODE == Constants.Mode.SIM) {
            this.mechanismVisualizer = new MechanismVisualizer(drivetrain);
        }
    }

    private void configureButtonBindings() {

        driverControls.zeroAll.onTrue(leds.whileRunning(superstructure.zeroAll(), LEDState.ZEROING));

        driverControls.intakeTipped.onTrue(superstructure.intakeTipped());
        driverControls.intake.onTrue(superstructure.intakeNormal());

        driverControls.dropTipped.onTrue(superstructure.dropTipped());
        driverControls.drop.onTrue(superstructure.dropNormal());

        driverControls.stowConeNormal.onTrue(superstructure.stowConeNormal());
        driverControls.stow.onTrue(superstructure.stow());
        driverControls.stowConeTipped.onTrue(superstructure.stowConeTipped());

        driverControls.driveToAprilTag.whileTrue(
                leds.whileRunning(AutoAlignCommands.alignToScorePose(drivetrain), LEDState.ALIGNING));

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(driverControls.controller.getHID()));
        // TODO need to reset to filed position
        driverControls.zeroDriveOrientation.onTrue(Commands.runOnce(() -> drivetrain.zeroFieldOrientationManual()));

        // Copilot: zero mechanisms
        copilotControls.zeroAll.onTrue(leds.whileRunning(superstructure.zeroAll(), LEDState.ZEROING));
        copilotControls.zeroElevator.onTrue(leds.whileRunning(elevator.performZeroOperation(), LEDState.ZEROING));
        copilotControls.zeroArm.onTrue(leds.whileRunning(arm.performZeroingSequence(), LEDState.ZEROING));
        copilotControls.zeroWrist.onTrue(leds.whileRunning(wrist.performZeroingSequence(), LEDState.ZEROING));

        // Copilot: run rollers only while held
        copilotControls.runIntake.whileTrue(intake.runRollers(IntakeState.INTAKE_NORMAL));
        copilotControls.runOuttake.whileTrue(intake.runRollers(IntakeState.OUTTAKE_NORMAL));
        copilotControls.runIntakeTipped.whileTrue(intake.runRollers(IntakeState.INTAKE_TIPPED));
        copilotControls.runOuttakeTipped.whileTrue(intake.runRollers(IntakeState.OUTTAKE_TIPPED));
    }

    private void configureLEDs() {
        leds.setCondition(LEDState.INTAKING, () -> {
            IntakeState s = intake.getState();
            return s == IntakeState.INTAKE_NORMAL || s == IntakeState.INTAKE_TIPPED;
        });
        leds.setCondition(LEDState.OUTTAKING, () -> {
            IntakeState s = intake.getState();
            return s == IntakeState.OUTTAKE_NORMAL || s == IntakeState.OUTTAKE_TIPPED;
        });
        leds.setCondition(LEDState.HOLDING, () -> {
            IntakeState s = intake.getState();
            return s == IntakeState.HOLD_NORMAL || s == IntakeState.HOLD_TIPPED;
        });
    }

    private void configureAutoRoutines() {}

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        // Zero all mechanisms (arm, wrist, elevator), then stow
        return leds.whileRunning(superstructure.zeroAll(), LEDState.ZEROING).withName("ZeroMechanismsAuto");
    }

    public void updateSimulation() {
        mechanismVisualizer.update();
    }
}
