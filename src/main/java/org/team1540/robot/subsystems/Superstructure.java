package org.team1540.robot.subsystems;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import org.littletonrobotics.junction.AutoLogOutput;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Elevator.Elevator;
import org.team1540.robot.subsystems.Intake.Intake;
import org.team1540.robot.subsystems.Wrist.Wrist;

public class Superstructure {
    public enum SuperstructureState {
        // GOOD
        STOW(Elevator.ElevatorState.STOW, Arm.ArmState.STOW, Wrist.WristState.STOW),
        // GOOD
        INTAKE_TIPPED(Elevator.ElevatorState.INTAKE_TIPPED, Arm.ArmState.INTAKE_TIPPED, Wrist.WristState.INTAKE_TIPPED),
        // GOOD
        INTAKE_UPRIGHT(
                Elevator.ElevatorState.INTAKE_UPRIGHT, Arm.ArmState.INTAKE_UPRIGHT, Wrist.WristState.INTAKE_UPRIGHT),
        // GOOD
        INTAKE_UPRIGHT_INVERTED(
                Elevator.ElevatorState.INTAKE_UPRIGHT_INVERTED,
                Arm.ArmState.INTAKE_UPRIGHT_INVERTED,
                Wrist.WristState.INTAKE_UPRIGHT_INVERTED),
        // GOOD
        STOW_CONE(Elevator.ElevatorState.STOW, Arm.ArmState.STOW_CONE, Wrist.WristState.STOW_CONE),

        // GOOD
        STOW_CONE_INVERTED(
                Elevator.ElevatorState.STOW, Arm.ArmState.STOW_CONE_INVERTED, Wrist.WristState.STOW_CONE_INVERTED);

        public final Elevator.ElevatorState elevatorState;
        public final Arm.ArmState armState;
        public final Wrist.WristState intakeState;

        SuperstructureState(Elevator.ElevatorState elevatorState, Arm.ArmState armState, Wrist.WristState intakeState) {
            this.armState = armState;
            this.elevatorState = elevatorState;
            this.intakeState = intakeState;
        }
    }

    public SuperstructureState actionState;
    public SuperstructureState goalState;
    private Elevator elevator;
    private Arm arm;
    private Wrist wrist;
    private Intake intake;

    public Superstructure(Elevator elevator, Arm arm, Wrist wrist, Intake intake) {
        this.elevator = elevator;
        this.arm = arm;
        this.wrist = wrist;
        this.intake = intake;
        this.goalState = SuperstructureState.STOW;
        this.actionState = SuperstructureState.STOW;
    }

    @AutoLogOutput
    public SuperstructureState getGoalState() {
        return goalState;
    }

    public Command setGoal(SuperstructureState state) {
        return Commands.run(
                () -> {
                    Command command = Commands.none();

                    final double elevatorChange = state.elevatorState.position - goalState.elevatorState.position;
                    final Rotation2d armChange =
                            Rotation2d.fromDegrees(state.armState.position().getDegrees()
                                    - goalState.armState.position().getDegrees());
                    // + being rotating up.
                    Rotation2d currentWristRelative =
                            Rotation2d.fromDegrees(-(90 - wrist.getPosition().getDegrees())
                                    - arm.getPosition().getDegrees());
                    Rotation2d stateWristRelative = Rotation2d.fromDegrees(
                            -(90 - state.intakeState.position().getDegrees())
                                    - state.armState.position().getDegrees());
                    final Rotation2d wristChangeRelativeToArm =
                            Rotation2d.fromDegrees(stateWristRelative.getDegrees() - currentWristRelative.getDegrees());

                    final Arm.ArmState armState;
                    final Elevator.ElevatorState elevatorState;
                    final Wrist.WristState wristState;

                    /*
                    State errors that will break something:
                    Going from  - to
                    STOW_CONE - STOW_CONE_INVERTED
                    STOW_CONE - SCORE_CONE_INVERTED

                    STOW_CONE_INVERTED - INTAKE_TIPPED
                    STOW_CONE_INVERTED - STOW / STOW_CONE


                     */

                    // Only safeguard for arm:
                    // 1. If we have a cone the arm state must reflect that.
                    if (intake.hasCon() && goalState.armState == Arm.ArmState.STOW) {
                        armState = Arm.ArmState.STOW_CONE;
                    } else armState = goalState.armState;

                    // No safeguard for elevator I can think of yet.
                    elevatorState = goalState.elevatorState;

                    // Only safeguard for wrist:
                    // 1. If we have a cone that was picket up backwards we cannot stow normally
                    if (intake.hasCon()
                            && goalState.intakeState == Wrist.WristState.STOW
                            && actionState.intakeState != Wrist.WristState.INTAKE_UPRIGHT_INVERTED) {
                        wristState = Wrist.WristState.STOW_CONE;
                    } else wristState = goalState.intakeState;

                    // if elelvator intake tippeD
                    elevator.goToSetpoint(elevatorState);
                    arm.commandMoveToState(armState);
                    wrist.commandMoveToState(wristState);

                    this.actionState = this.goalState;
                },
                (Subsystem) this);
    }
}
