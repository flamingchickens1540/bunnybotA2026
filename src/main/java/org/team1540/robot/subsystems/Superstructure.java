package org.team1540.robot.subsystems;

import edu.wpi.first.math.geometry.Rotation2d;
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

/**
 * Coordinates the elevator, arm, wrist, and intake. Uses inverse kinematics to turn a target
 * end-effector position (inches) and wrist angle into setpoints for each mechanism.
 */
public class Superstructure extends SubsystemBase {
    /**
     * Preset end-effector targets: position in inches (x forward, y up) and wrist angle.
     */
    public enum SuperstructureState {
        INTAKE_TIPPED(new Translation2d(18.5, 7.5), Rotation2d.fromDegrees(70), true),
        DROP_NORMAL(new Translation2d(19.5, 40), Rotation2d.fromDegrees(0), false),
        INTAKE_UP(new Translation2d(19.5, 14.5), Rotation2d.fromDegrees(180), false);

        private final Translation2d translation;
        private final Rotation2d writRotation;
        private final boolean intakeNormal;

        SuperstructureState(Translation2d translation2d, Rotation2d writRotation, boolean intakeNormal) {
            this.translation = translation2d;
            this.writRotation = writRotation;
            this.intakeNormal = intakeNormal;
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

    /**
     * @return the current superstructure state
     */
    @AutoLogOutput
    public SuperstructureState getState() {
        return state;
    }

    /**
     * Moves to the given preset, then runs the intake.
     *
     * @param thingy the preset to move to
     */
    public Command doThing(SuperstructureState thingy) {
        return Commands.defer(
                () -> Commands.sequence(
                        goTo(thingy.translation, thingy.writRotation),
                        (thingy.intakeNormal ? intake.intakeCommand() : intake.outtakeCommand())),
                Set.of(elevator, arm, wrist, intake));
    }

    /**
     * Solves IK and moves the elevator, arm, and wrist in parallel. Does nothing and raises an alert
     * if the target is out of reach.
     *
     * @param posTo    target end-effector position in inches (x forward, y up)
     * @param wristPos desired wrist angle relative to the ground
     */
    public Command goTo(Translation2d posTo, Rotation2d wristPos) {
        return Commands.defer(
                () -> {
                    if (wristPos == null) {
                        return null;
                    }
                    if (posTo.getX() > 19.5 || posTo.getX() < 9.5 || posTo.getY() < 3 || posTo.getY() > 60) {
                        IK_OUT_RANGE.set(true);
                        return Commands.none();
                    }
                    double armExtensionDelta = 10 - (19.5 - posTo.getX());

                    Rotation2d armAngle = Rotation2d.fromRadians(-Math.acos(armExtensionDelta / 10));

                    // Wrist is geared through the arm, so arm motion must be compensated for
                    Rotation2d wristAngle = Rotation2d.fromDegrees(
                            ((armAngle.getDegrees() - 90) * WristConstants.WRIST_GEAR_RATIO_TO_ARM)
                                    + (-90 - armAngle.getDegrees() + wristPos.getDegrees()));

                    double amrHeightDelta = Math.sin(armAngle.getRadians()) * 10;

                    double elevatorHeightInches = posTo.getY() - amrHeightDelta - 10;

                    return Commands.parallel(
                            elevator.goToSetpoint(Units.inchesToMeters(elevatorHeightInches)),
                            arm.commandMoveToPosition(armAngle),
                            wrist.commandMoveToPosition(wristAngle));
                },
                Set.of(elevator, arm, wrist));
    }

    //    @AutoLogOutput(key = "Superstructure/IK")
    //    private Translation2d calculateIK() {
    //        Translation2d ik = new Translation2d();
    //        ik = ik.plus(new Translation2d(9.5, Units.metersToInches(elevator.getPosition()) + 10));
    //        ik = ik.plus(new Translation2d(
    //                Math.cos(arm.getPosition().getRadians()) * 10,
    //                Math.sin(arm.getPosition().getRadians()) * 10));
    //        ik = ik.times(0.0254);
    //        return ik;
    //    }
}
