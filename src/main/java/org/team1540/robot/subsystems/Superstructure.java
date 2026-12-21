package org.team1540.robot.subsystems;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Intake.Intake;
import org.team1540.robot.subsystems.Wrist.Wrist;
import org.team1540.robot.subsystems.Wrist.WristConstants;
import org.team1540.robot.subsystems.elevator.Elevator;

public class Superstructure extends SubsystemBase {
    public static final double PIVOT_X_IN = 9.5;
    public static final double PIVOT_HEIGHT_ABOVE_CARRIAGE_IN = 10;
    public static final double ARM_LENGTH_IN = 10;
    public static final double WRIST_GROUND_OFFSET_DEG = -90;
    public static final double ARM_DEPLOY_HEIGHT_IN = 20;

    public enum SuperstructureState {
        STOW(1, Rotation2d.fromDegrees(100), Rotation2d.fromDegrees(90)),
        STOW_CONE(1, Rotation2d.fromDegrees(70), Rotation2d.fromDegrees(278)),
        STOW_TIPPED_CONE(1, Rotation2d.fromDegrees(90), Rotation2d.fromDegrees(140)),
        DROP_TIPPED(40, Rotation2d.fromDegrees(45), Rotation2d.fromDegrees(20)),
        DROP_NORMAL(40, Rotation2d.fromDegrees(0), Rotation2d.fromDegrees(190)),
        DROP_NORMAL_AGGRESSIVE(40, Rotation2d.fromDegrees(60), Rotation2d.fromDegrees(60)),
        INTAKE_TIPPED(5.5, Rotation2d.fromDegrees(-45), Rotation2d.fromDegrees(70)),
        INTAKE(4.25, Rotation2d.fromDegrees(0), Rotation2d.fromDegrees(180));

        public final double elevatorHeightInches;
        public final Rotation2d armAngle;
        public final Rotation2d wristAngle;

        SuperstructureState(double elevatorHeightInches, Rotation2d armAngle, Rotation2d wristAngle) {
            this.elevatorHeightInches = elevatorHeightInches;
            this.armAngle = armAngle;
            this.wristAngle = wristAngle;
        }

        public Translation2d endEffectorPosition() {
            return forwardKinematics(elevatorHeightInches, armAngle);
        }
    }

    public SuperstructureState state;

    private Alert IK_OUT_RANGE = new Alert("IK Positon out of range", Alert.AlertType.kError);
    private final Elevator elevator;
    private final Arm arm;
    private final Wrist wrist;
    private final Intake intake;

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

    public Command goTo(SuperstructureState thingy) {
        return Commands.parallel(goToJoints(thingy.elevatorHeightInches, thingy.armAngle, thingy.wristAngle));
    }

    public Command goToElev(SuperstructureState thingy) {
        return Commands.parallel(goToJointElevFirst(thingy.elevatorHeightInches, thingy.armAngle, thingy.wristAngle));
    }

    public Command goToJoints(double elevatorHeightInches, Rotation2d armAngle, Rotation2d wristAngle) {
        return Commands.parallel(
                elevator.goToSetpoint(Units.inchesToMeters(elevatorHeightInches)),
                arm.commandMoveToPosition(armAngle),
                wrist.commandMoveToPosition(wristMotorAngle(armAngle, wristAngle)));
    }

    public Command goToJointElevFirst(double elevatorHeightInches, Rotation2d armAngle, Rotation2d wristAngle) {
        // Deploy the arm/wrist once the elevator is partway up, instead of waiting for it to finish.
        // Clamp the trigger height to half the target so low setpoints can't wait forever.
        double deployHeightMeters = Units.inchesToMeters(Math.min(ARM_DEPLOY_HEIGHT_IN, elevatorHeightInches / 2.0));
        return Commands.parallel(
                elevator.goToSetpoint(Units.inchesToMeters(elevatorHeightInches)),
                Commands.waitUntil(() -> elevator.getPosition() >= deployHeightMeters)
                        .andThen(Commands.parallel(
                                arm.commandMoveToPosition(armAngle),
                                wrist.commandMoveToPosition(wristMotorAngle(armAngle, wristAngle)))));
    }

    public static Rotation2d wristMotorAngle(Rotation2d armAngle, Rotation2d wristAngle) {
        return Rotation2d.fromDegrees(((armAngle.getDegrees() - 90) * WristConstants.WRIST_GEAR_RATIO_TO_ARM)
                + (WRIST_GROUND_OFFSET_DEG - armAngle.getDegrees() + wristAngle.getDegrees()));
    }

    public static Translation2d forwardKinematics(double elevatorHeightInches, Rotation2d armAngle) {
        return new Translation2d(
                PIVOT_X_IN + ARM_LENGTH_IN * armAngle.getCos(),
                elevatorHeightInches + PIVOT_HEIGHT_ABOVE_CARRIAGE_IN + ARM_LENGTH_IN * armAngle.getSin());
    }

    public Command zeroAll() {
        return Commands.sequence(
                        Commands.parallel(arm.performZeroingSequence(), wrist.performZeroingSequence()),
                        elevator.performZeroOperation())
                .andThen(wrist.performZeroingSequence())
                .andThen(stow());
    }

    @AutoLogOutput(key = "Superstructure/IK")
    private Translation2d calculateIK() {
        return forwardKinematics(Units.metersToInches(elevator.getPosition()), arm.getPosition())
                .times(0.0254);
    }

    public Command intakeNormal() {
        return Commands.parallel(goTo(SuperstructureState.INTAKE), intake.intakeNormal())
                .andThen(stowConeNormal());
    }

    public Command intakeTipped() {
        return Commands.parallel(goTo(SuperstructureState.INTAKE_TIPPED), intake.intakeTipped())
                .andThen(stowConeTipped());
    }

    public Command stow() {
        return Commands.parallel(goTo(SuperstructureState.STOW), (intake.doState(Intake.IntakeState.STILL)));
    }

    public Command stowConeNormal() {
        return Commands.parallel(goTo(SuperstructureState.STOW_CONE), intake.doState(Intake.IntakeState.HOLD_NORMAL));
    }

    public Command stowConeTipped() {
        return Commands.parallel(
                goTo(SuperstructureState.STOW_TIPPED_CONE), intake.doState(Intake.IntakeState.HOLD_TIPPED));
    }

    public Command dropNormal() {
        return Commands.sequence(
                        goToElev(SuperstructureState.DROP_NORMAL), Commands.waitSeconds(0.3), intake.dropNormal())
                .andThen(goTo(SuperstructureState.STOW));
    }

    public Command dropNormalAggressive() {
        return Commands.sequence(
                        goToElev(SuperstructureState.DROP_NORMAL_AGGRESSIVE),
                        Commands.waitSeconds(0.2),
                        intake.dropNormal())
                .andThen(goTo(SuperstructureState.STOW));
    }

    public Command dropTipped() {
        return Commands.sequence(
                        goToElev(SuperstructureState.DROP_TIPPED), Commands.waitSeconds(0.2), intake.dropTipped())
                .andThen(goTo(SuperstructureState.STOW));
    }
}
