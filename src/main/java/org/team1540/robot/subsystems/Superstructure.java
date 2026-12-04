package org.team1540.robot.subsystems;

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
        STOW(
                Elevator.ElevatorState.STOW,
                Arm.ArmState.STOW,
                Wrist.WristState.STOW),
        // GOOD
        STOW_CONE
                (Elevator.ElevatorState.STOW,
                Arm.ArmState.STOW_CONE,
                Wrist.WristState.STOW_CONE),
        // GOOD
        STOW_CONE_INVERTED(
                Elevator.ElevatorState.STOW,
                Arm.ArmState.STOW_CONE_INVERTED,
                Wrist.WristState.STOW_CONE_INVERTED),
        // GOOD
        INTAKE_TIPPED(
                Elevator.ElevatorState.INTAKE_TIPPED,
                Arm.ArmState.INTAKE_TIPPED,
                Wrist.WristState.INTAKE_TIPPED),
        // GOOD
        INTAKE_UPRIGHT(
                Elevator.ElevatorState.INTAKE_UPRIGHT,
                Arm.ArmState.INTAKE_UPRIGHT,
                Wrist.WristState.INTAKE_UPRIGHT),
        // GOOD
        INTAKE_UPRIGHT_INVERTED(
                Elevator.ElevatorState.INTAKE_UPRIGHT_INVERTED,
                Arm.ArmState.INTAKE_UPRIGHT_INVERTED,
                Wrist.WristState.INTAKE_UPRIGHT_INVERTED),
        SCORE_NORMAL(
                Elevator.ElevatorState.SCORE_NORMAL,
                Arm.ArmState.SCORE_NORMAL,
                Wrist.WristState.SCORE_NORMAL),
        SCORE_INVERTED(
                Elevator.ElevatorState.SCORE_INVERTED,
                Arm.ArmState.SCORE_INVERTED,
                Wrist.WristState.SCORE_INVERTED);




        public final Elevator.ElevatorState elevatorState;
        public final Arm.ArmState armState;
        public final Wrist.WristState intakeState;

        SuperstructureState(Elevator.ElevatorState elevatorState, Arm.ArmState armState, Wrist.WristState intakeState) {
            this.armState = armState;
            this.elevatorState = elevatorState;
            this.intakeState = intakeState;
        }
    }


    public SuperstructureState state;
    private Elevator elevator;
    private Arm arm;
    private Wrist wrist;
    private Intake intake;

    public Superstructure(Elevator elevator, Arm arm, Wrist wrist, Intake intake) {
        this.elevator = elevator;
        this.arm = arm;
        this.wrist = wrist;
        this.intake = intake;
        this.state = SuperstructureState.STOW;

    }

    @AutoLogOutput
    public SuperstructureState getState() {
        return state;
    }

    public Command setGoal(SuperstructureState goalState) {
        return Commands.run(
                () -> {
                    Command command = Commands.none();

                    final Arm.ArmState armState;
                    final Elevator.ElevatorState elevatorState;
                    final Wrist.WristState wristState;

                    switch (goalState) {
                        case STOW -> {
                            if (!intake.hasCone()) state = goalState;
                        }
                        case STOW_CONE -> {
                            // we can go to this if
                            // we don't have a cone backwards
                            if (state != SuperstructureState.INTAKE_UPRIGHT_INVERTED && intake.hasCone())
                                state = goalState;
                            else state = SuperstructureState.STOW;
                        }
                        case STOW_CONE_INVERTED -> {
                            // we can go to this if
                            // we dont have a cone forwards
                            if (state != SuperstructureState.INTAKE_UPRIGHT &
                                    state != SuperstructureState.INTAKE_TIPPED &
                                    intake.hasCone())
                                state = goalState;
                            else state = SuperstructureState.STOW;

                        }
                        case INTAKE_TIPPED -> {
                            // we can go to this if
                            // we dont have a cone
                            if (!intake.hasCone()) state = goalState;
                        }
                        case INTAKE_UPRIGHT -> {
                            // we can go to this if
                            // we dont have a cone
                            if (!intake.hasCone()) state = goalState;
                        }
                        case INTAKE_UPRIGHT_INVERTED -> {
                            // we can go to this if
                            // we dont have a cone
                            if (!intake.hasCone()) state = goalState;
                        }
                        case SCORE_NORMAL -> {
                            if (state != SuperstructureState.INTAKE_UPRIGHT_INVERTED) state = goalState;
                        }
                        case SCORE_INVERTED -> {
                            if (state != SuperstructureState.INTAKE_TIPPED && state != SuperstructureState.INTAKE_UPRIGHT) state = goalState;
                        }
                    }



                    /*
                    If:
                    1. Current state is stow inverted
                    1. Current state is intake inverted

                    2. Goal state is stow
                    2. Goal state is stow cone
                    2. Goal state is intake tipped

                    3. Intake has a cone
                    Do:
                    1. State is to stow inverted
                     */
//                    if (
//                            (this.state == SuperstructureState.STOW_CONE_INVERTED ||
//                            this.state == SuperstructureState.INTAKE_UPRIGHT_INVERTED)
//                            && (goalState == SuperstructureState.STOW ||
//                            goalState == SuperstructureState.STOW_CONE ||
//                            goalState == SuperstructureState.INTAKE_TIPPED)
//                            && intake.hasCone()
//                    ) {
//                        this.state =  SuperstructureState.STOW_CONE_INVERTED;
//                    }
//
//
//                    if (
//                            (this.state == SuperstructureState.STOW_CONE)
//                                    && (goalState == SuperstructureState.STOW_CONE_INVERTED ||
//                                    goalState == SuperstructureState.STOW)
//                    ) {
//                       this.state
//                    }

                    /*
                    State errors that will break something:
                    From  - to  - resolution
                    STOW_CONE - STOW_CONE_INVERTED - STOW_CONE
                    STOW_CONE - SCORE_CONE_INVERTED - STOW_CONE


                    STOW_CONE_INVERTED - INTAKE_TIPPED - STOW_CONE_INVERTED
                    STOW_CONE_INVERTED - STOW / STOW_CONE - STOW_CONE_INVERTED

                    INTAKE_INVERTED - STOW / STOW_CONE - STOW_CONE_INVERTED
                     */


                    // Only safeguard for arm:
//                    // 1. If we have a cone the arm state must reflect that.
//                    if (intake.hasCone() && this.state.armState == Arm.ArmState.STOW) {
//                        armState = Arm.ArmState.STOW_CONE;
//                    } else armState = this.state.armState;
//
//                    // No safeguard for elevator I can think of yet.
//                    elevatorState = this.state.elevatorState;

                    // Only safeguard for wrist:
                    // 1. If we have a cone that was picket up backwards we cannot stow normally
//                    if (intake.hasCone()
//                            && this.state.intakeState == Wrist.WristState.STOW
//                            && actionState.intakeState != Wrist.WristState.INTAKE_UPRIGHT_INVERTED) {
//                        wristState = Wrist.WristState.STOW_CONE;
//                    } else wristState = this.state.intakeState;
//
//                    // if elelvator intake tippeD
//                    elevator.goToSetpoint(elevatorState);
//                    arm.commandMoveToState(armState);
//                    wrist.commandMoveToState(wristState);
//
//                    this.actionState = this.state;
//                },
//                (Subsystem) this);}
                }, (Subsystem) this);
    }
}
//final double elevatorChange = state.elevatorState.position - goalState.elevatorState.position;
//final Rotation2d armChange =
//        Rotation2d.fromDegrees(state.armState.position().getDegrees()
//                - goalState.armState.position().getDegrees());
//// + being rotating up.
//Rotation2d currentWristRelative =
//        Rotation2d.fromDegrees(-(90 - wrist.getPosition().getDegrees())
//                - arm.getPosition().getDegrees());
//Rotation2d stateWristRelative = Rotation2d.fromDegrees(
//        -(90 - state.intakeState.position().getDegrees())
//                - state.armState.position().getDegrees());
//final Rotation2d wristChangeRelativeToArm =
//        Rotation2d.fromDegrees(stateWristRelative.getDegrees() - currentWristRelative.getDegrees());

