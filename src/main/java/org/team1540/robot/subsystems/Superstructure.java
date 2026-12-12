package org.team1540.robot.subsystems;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Set;
import org.littletonrobotics.junction.AutoLogOutput;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Intake.Intake;
import org.team1540.robot.subsystems.Wrist.Wrist;
import org.team1540.robot.subsystems.Wrist.WristConstants;
import org.team1540.robot.subsystems.elevator.Elevator;

public class Superstructure extends SubsystemBase {
    public enum SuperstructureState { // 18.897
        INTAKE_TIPPED(new Translation2d(18.5, 7.5), Rotation2d.fromDegrees(70)),
        DROP_NORMAL(new Translation2d(19.5, 40), Rotation2d.fromDegrees(0));
        private final Translation2d translation;
        private final Rotation2d writRotation;

        SuperstructureState(Translation2d translation2d, Rotation2d writRotation) {
            this.translation = translation2d;
            this.writRotation = writRotation;
        }
    }

    public SuperstructureState state;

    private Alert IK_OUT_RANGE = new Alert("IK Positon out of range", Alert.AlertType.kError);
    private Elevator elevator;
    private Arm arm;
    private Wrist wrist;
    private Intake intake;
    private Transform2d position;
    private Rotation2d rotation;

    public Superstructure(Elevator elevator, Arm arm, Wrist wrist, Intake intake) {
        this.elevator = elevator;
        this.arm = arm;
        this.wrist = wrist;
        this.intake = intake;
    }

    @AutoLogOutput
    public SuperstructureState getState() {
        return state;
    }

    public Command doThing(SuperstructureState thingy) {
        return Commands.defer(
                () -> Commands.sequence(goTo(thingy.translation, thingy.writRotation), intake.intakeCommand()),
                Set.of(elevator, arm, wrist, intake));
    }

    // 10 up
    // 19.5 forwards to wrist
    // 9.5 forwards to arm

    // 17 forwards
    // SOH
    // CAH
    // TOA
    public Command goTo(Translation2d posTo, Rotation2d wristPos) {
        return Commands.defer(
                () -> {

                    // we know hypot = 10
                    // bottom is this
                    if (posTo.getX() > 19.5 || posTo.getX() < 9.5 || posTo.getY() < 3 || posTo.getY() > 60) {
                        IK_OUT_RANGE.set(true);
                        return Commands.none();
                    }
                    // arm calcs
                    double armExtensionDelta = 10 - (19.5 - posTo.getX());

                    Rotation2d armAngle = Rotation2d.fromRadians(-Math.acos(armExtensionDelta / 10));
                    // arm = -20
                    // dif from 90 = -110
                    // wrist = -73

                    Rotation2d wristAngle = Rotation2d.fromDegrees(
                            ((armAngle.getDegrees() - 90) * WristConstants.WRIST_GEAR_RATIO_TO_ARM)
                                    + (-90 - armAngle.getDegrees() + wristPos.getDegrees()));
                    // - (90 + armAngle.getDegrees() + wristPos.getDegrees()));

                    double amrHeightDelta = Math.sin(armAngle.getRadians()) * 10;

                    //                    if (posTo.getY() < 10 + amrHeightDelta) {
                    //                        armAngle = Rotation2d.fromDegrees(-armAngle.getDegrees());
                    //                        amrHeightDelta *= -1;
                    //                    }

                    // elevator height = 20 - 3 - 10
                    // elevator height = 7
                    // cuz 20 desired - 3 from arm - 10 initaly
                    double elevatorHeightInches = posTo.getY() - amrHeightDelta - 10;

                    return Commands.parallel(
                            elevator.goToSetpoint(Units.inchesToMeters(elevatorHeightInches)),
                            arm.commandMoveToPosition(armAngle),
                            wrist.commandMoveToPosition(wristAngle));
                    // Rotation2d.fromDegrees((90 + armAngle.getDegrees() - wristPos.getDegrees()))));
                },
                Set.of(elevator, arm, wrist));
    }
}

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
