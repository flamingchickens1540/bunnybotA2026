package org.team1540.robot.subsystems;

import static org.team1540.robot.subsystems.Superstructure.SuperstructureState.*;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Set;
import org.littletonrobotics.junction.AutoLogOutput;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Elevator.Elevator;
import org.team1540.robot.subsystems.Intake.Intake;
import org.team1540.robot.subsystems.Wrist.Wrist;

/**
 * Subsystem that coordinates the {@link Elevator}, {@link Arm}, {@link Wrist} and {@link Intake} so
 * that the mechanisms always move together into a safe, consistent pose.
 *
 * <p>Each pose is a {@link SuperstructureState}, which pairs one preset from each mechanism.
 * Callers ask for a goal with {@link #setGoal(SuperstructureState)}. The superstructure may refuse
 * or redirect that goal depending on the current state and whether a cone is held.
 */
public class Superstructure extends SubsystemBase {
    /**
     * Whole-robot poses. Each one combines an {@link Elevator.ElevatorState}, an
     * {@link Arm.ArmState} and a {@link Wrist.WristState}.
     *
     * <p>"Inverted" states handle a cone that was picked up from the back side, which must be
     * stowed and scored the opposite way.
     */
    public enum SuperstructureState {
        /** Stowed with no game piece. */
        STOW(Elevator.ElevatorState.STOW, Arm.ArmState.STOW, Wrist.WristState.STOW),
        /** Stowed holding a cone picked up normally. */
        STOW_CONE(Elevator.ElevatorState.STOW, Arm.ArmState.STOW_CONE, Wrist.WristState.STOW_CONE),
        /** Stowed holding a cone picked up inverted. */
        STOW_CONE_INVERTED(
                Elevator.ElevatorState.STOW, Arm.ArmState.STOW_CONE_INVERTED, Wrist.WristState.STOW_CONE_INVERTED),
        /** Intaking a cone lying on its side. */
        INTAKE_TIPPED(Elevator.ElevatorState.INTAKE_TIPPED, Arm.ArmState.INTAKE_TIPPED, Wrist.WristState.INTAKE_TIPPED),
        /** Intaking a standing cone. */
        INTAKE_UPRIGHT(
                Elevator.ElevatorState.INTAKE_UPRIGHT, Arm.ArmState.INTAKE_UPRIGHT, Wrist.WristState.INTAKE_UPRIGHT),
        /** Intaking a standing cone from the inverted side. */
        INTAKE_UPRIGHT_INVERTED(
                Elevator.ElevatorState.INTAKE_UPRIGHT_INVERTED,
                Arm.ArmState.INTAKE_UPRIGHT_INVERTED,
                Wrist.WristState.INTAKE_UPRIGHT_INVERTED),
        /** Scoring a cone held normally. */
        SCORE_NORMAL(Elevator.ElevatorState.SCORE_NORMAL, Arm.ArmState.SCORE_NORMAL, Wrist.WristState.SCORE_NORMAL),
        /** Scoring a cone held inverted. */
        SCORE_INVERTED(
                Elevator.ElevatorState.SCORE_INVERTED, Arm.ArmState.SCORE_INVERTED, Wrist.WristState.SCORE_INVERTED);

        /** Elevator preset for this pose. */
        public final Elevator.ElevatorState elevatorState;
        /** Arm preset for this pose. */
        public final Arm.ArmState armState;
        /** Wrist preset for this pose. (The field is named {@code intakeState} but holds a {@link Wrist.WristState}.) */
        public final Wrist.WristState intakeState;

        /**
         * Creates a superstructure state.
         *
         * @param elevatorState elevator preset
         * @param armState arm preset
         * @param intakeState wrist preset
         */
        SuperstructureState(Elevator.ElevatorState elevatorState, Arm.ArmState armState, Wrist.WristState intakeState) {
            this.armState = armState;
            this.elevatorState = elevatorState;
            this.intakeState = intakeState;
        }
    }

    /** The state the superstructure is currently in or moving to. Starts at {@link SuperstructureState#STOW}. */
    public SuperstructureState state;

    private Elevator elevator;
    private Arm arm;
    private Wrist wrist;
    private Intake intake;

    /**
     * Creates the superstructure in the {@link SuperstructureState#STOW} state.
     *
     * @param elevator the elevator subsystem
     * @param arm the arm subsystem
     * @param wrist the wrist subsystem
     * @param intake the intake, used to check whether a cone is held
     */
    public Superstructure(Elevator elevator, Arm arm, Wrist wrist, Intake intake) {
        this.elevator = elevator;
        this.arm = arm;
        this.wrist = wrist;
        this.intake = intake;
        this.state = STOW;
    }

    /**
     * Returns the current superstructure state. Logged automatically by AdvantageKit.
     *
     * @return the current state
     */
    @AutoLogOutput
    public SuperstructureState getState() {
        return state;
    }

    /**
     * Creates a command that requests a new goal state, applying safety rules about cone
     * orientation.
     *
     * <p>Transition rules:
     * <ul>
     *   <li>{@code STOW}, {@code INTAKE_TIPPED}, {@code INTAKE_UPRIGHT},
     *       {@code INTAKE_UPRIGHT_INVERTED}: allowed only when no cone is held. Otherwise the state
     *       is unchanged.</li>
     *   <li>{@code STOW_CONE}: allowed only if a cone is held and the current state is not
     *       {@code INTAKE_UPRIGHT_INVERTED}. Otherwise the state falls back to {@code STOW}.</li>
     *   <li>{@code STOW_CONE_INVERTED}: allowed only if a cone is held and the current state is
     *       neither {@code INTAKE_UPRIGHT} nor {@code INTAKE_TIPPED}. Otherwise the state falls back
     *       to {@code STOW}.</li>
     *   <li>{@code SCORE_NORMAL}: allowed unless the current state is
     *       {@code INTAKE_UPRIGHT_INVERTED}. Otherwise the state is unchanged.</li>
     *   <li>{@code SCORE_INVERTED}: allowed unless the current state is {@code INTAKE_TIPPED} or
     *       {@code INTAKE_UPRIGHT}. Otherwise the state is unchanged.</li>
     * </ul>
     *
     * <p>This only updates {@link #state}. It does not command the mechanisms yet, because that
     * code is still commented out.
     *
     * @param goalState the requested state
     * @return a command that requires this subsystem and applies the transition rules every loop
     *     while it is scheduled
     */
    public Command setGoal(SuperstructureState goalState) {
        return Commands.defer(
                () -> {
                    final Arm.ArmState armState;
                    final Elevator.ElevatorState elevatorState;
                    final Wrist.WristState wristState;

                    switch (goalState) {
                        case STOW, INTAKE_TIPPED, INTAKE_UPRIGHT, INTAKE_UPRIGHT_INVERTED -> {
                            if (!intake.hasCone()) state = goalState;
                        }

                        case STOW_CONE -> {
                            // A cone picked up inverted can't be stowed the normal way.
                            if (state != SuperstructureState.INTAKE_UPRIGHT_INVERTED && intake.hasCone())
                                state = goalState;
                            else state = STOW;
                        }
                        case STOW_CONE_INVERTED -> {
                            // A cone picked up the normal way can't be stowed inverted.
                            if (state != SuperstructureState.INTAKE_UPRIGHT
                                    & state != SuperstructureState.INTAKE_TIPPED
                                    & intake.hasCone()) state = goalState;
                            else state = STOW;
                        }
                        case SCORE_NORMAL -> {
                            if (state != SuperstructureState.INTAKE_UPRIGHT_INVERTED) state = goalState;
                        }
                        case SCORE_INVERTED -> {
                            if (state != SuperstructureState.INTAKE_TIPPED
                                    && state != SuperstructureState.INTAKE_UPRIGHT) state = goalState;
                        }
                    }
                    return Commands.parallel(
                            elevator.goToSetpoint(state.elevatorState),
                            arm.commandMoveToState(state.armState),
                            wrist.commandMoveToState(state.intakeState));
                    /*
                    Planned rule (not active yet, see the commented code below):
                    if the current state is STOW_CONE_INVERTED or INTAKE_UPRIGHT_INVERTED,
                    and the goal is STOW, STOW_CONE or INTAKE_TIPPED,
                    and a cone is held,
                    then go to STOW_CONE_INVERTED instead.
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
                    Transitions that would break something, and what to do instead:
                    From                      To                    Resolution
                    STOW_CONE                 STOW_CONE_INVERTED    stay in STOW_CONE
                    STOW_CONE                 SCORE_INVERTED        stay in STOW_CONE
                    STOW_CONE_INVERTED        INTAKE_TIPPED         stay in STOW_CONE_INVERTED
                    STOW_CONE_INVERTED        STOW / STOW_CONE      stay in STOW_CONE_INVERTED
                    INTAKE_UPRIGHT_INVERTED   STOW / STOW_CONE      go to STOW_CONE_INVERTED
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
                    // 1. If we have a cone that was picked up backwards we cannot stow normally
                    //                    if (intake.hasCone()
                    //                            && this.state.intakeState == Wrist.WristState.STOW
                    //                            && actionState.intakeState !=
                    // Wrist.WristState.INTAKE_UPRIGHT_INVERTED) {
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
                },
                Set.of(this, arm));
    }
}
// final double elevatorChange = state.elevatorState.position - goalState.elevatorState.position;
// final Rotation2d armChange =
//        Rotation2d.fromDegrees(state.armState.position().getDegrees()
//                - goalState.armState.position().getDegrees());
//// + being rotating up.
// Rotation2d currentWristRelative =
//        Rotation2d.fromDegrees(-(90 - wrist.getPosition().getDegrees())
//                - arm.getPosition().getDegrees());
// Rotation2d stateWristRelative = Rotation2d.fromDegrees(
//        -(90 - state.intakeState.position().getDegrees())
//                - state.armState.position().getDegrees());
// final Rotation2d wristChangeRelativeToArm =
//        Rotation2d.fromDegrees(stateWristRelative.getDegrees() - currentWristRelative.getDegrees());
