package org.team1540.robot.subsystems;

import org.littletonrobotics.junction.AutoLogOutput;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Elevator.Elevator;
import org.team1540.robot.subsystems.Intake.Intake;
import org.team1540.robot.subsystems.Wrist.Wrist;


public class Superstructure {
    public enum SuperstructureState {
        STOW(Elevator.ElevatorState.STOW, Arm.ArmState.STOW, Wrist.WristState.STOW),
        INTAKE_TIPPED(Elevator.ElevatorState.INTAKE_TIPPED, Arm.ArmState.INTAKE_TIPPED, Wrist.WristState.INTAKE_TIPPED),
        INTAKE_UPRIGHT(Elevator.ElevatorState.INTAKE_UPRIGHT, Arm.ArmState.INTAKE_UPRIGHT, Wrist.WristState.INTAKE_UPRIGHT),
        INTAKE_UPRIGHT_INVERTED(Elevator.ElevatorState.INTAKE_UPRIGHT_INVERTED, Arm.ArmState.INTAKE_UPRIGHT_INVERTED, Wrist.WristState.INTAKE_UPRIGHT_INVERTED);


        public final Elevator.ElevatorState elevatorState;
        public final Arm.ArmState armState;
        public final Wrist.WristState intakeState;

        SuperstructureState(Elevator.ElevatorState elevatorState, Arm.ArmState armState, Wrist.WristState intakeState) {
            this.armState = armState;
            this.elevatorState = elevatorState;
            this.intakeState = intakeState;
        }
    }

    public SuperstructureState goalState;
    private Elevator elevator;
    private Arm arm;
    private Wrist wrist;
    private Intake intake;




    public Superstructure (
            Elevator elevator,
            Arm arm,
            Wrist wrist,
            Intake intake
    ) {
        this.elevator = elevator;
        this.arm = arm;
        this.wrist = wrist;
        this.intake = intake;
        this.goalState = SuperstructureState.STOW;



    }

    @AutoLogOutput
    public SuperstructureState getGoalState() {
        return goalState;
    }
}
