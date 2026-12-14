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
 * Coordinates the elevator, arm, and wrist (plus the intake) so the driver can ask for one
 * end-effector position instead of moving each mechanism by hand. Inverse kinematics turns a target
 * position and wrist angle into an elevator height, arm angle, and wrist motor angle.
 *
 * <p>Coordinates are in inches in the robot's side view: x forward, y up. The arm is 10 in long
 * and pivots 9.5 in forward of the origin and 10 in above the elevator carriage.
 */
public class Superstructure extends SubsystemBase {
    // 18.5 8.5 75
    // 9.5 10
    /**
     * Preset end-effector targets: position in inches (x forward, y up), wrist angle relative to the
     * ground, and whether the intake should run in tipped-cone mode afterwards.
     */
    public enum SuperstructureState {
        /** Low and forward, to pick up a cone lying on its side. */
        INTAKE_TIPPED(new Translation2d(17.3, 5), Rotation2d.fromDegrees(104), true),
        /** Raised, wrist level, to drop a cone. */
        DROP_NORMAL(new Translation2d(17, 51.5), Rotation2d.fromDegrees(0), false),
        /** Raised, wrist flipped over, to drop a cone. */
        DROP_INVERSE(new Translation2d(19.5, 50), Rotation2d.fromDegrees(190), false),
        /** Tucked in over the robot for driving. */
        STOW(new Translation2d(6.5, 20), Rotation2d.fromDegrees(90), false),
        /** Forward and low, to pick up an upright cone. */
        INTAKE(new Translation2d(19.5, 15), Rotation2d.fromDegrees(180), false);

        private final Translation2d translation;
        private final Rotation2d writRotation;
        /** True only for picking up a tipped cone; everything else assumes an upright cone. */
        private final boolean tipped;

        SuperstructureState(Translation2d translation2d, Rotation2d writRotation, boolean tipped) {
            this.translation = translation2d;
            this.writRotation = writRotation;
            this.tipped = tipped;
        }
    }

    /** Last preset requested. Not set anywhere yet, so it stays null. */
    public SuperstructureState state;

    private Alert IK_OUT_RANGE = new Alert("IK Positon out of range", Alert.AlertType.kError);
    private final Elevator elevator;
    private final Arm arm;
    private final Wrist wrist;
    private final Intake intake;

    /** Takes the mechanisms to coordinate. They must already be constructed. */
    public Superstructure(Elevator elevator, Arm arm, Wrist wrist, Intake intake) {
        this.elevator = elevator;
        this.arm = arm;
        this.wrist = wrist;
        this.intake = intake;
    }

    /** @return the last preset requested (currently always null) */
    @AutoLogOutput
    public SuperstructureState getState() {
        return state;
    }

    /**
     * Moves to a preset, then runs the intake inward until the command ends. When it ends the
     * mechanisms stay where they are and the intake drops to its hold voltage. Meant for whileTrue
     * bindings.
     *
     * @param thingy the preset to move to
     */
    public Command doThing(SuperstructureState thingy) {
        return Commands.defer(
                () -> Commands.sequence(
                        goTo(thingy.translation, thingy.writRotation),
                        (thingy.tipped ? intake.intakeTippedHoldCommand() : intake.intakeHoldCommand())),
                Set.of(elevator, arm, wrist, intake));
    }

    /**
     * Solves inverse kinematics and moves the elevator, arm, and wrist at the same time. Ends when all
     * three reach their setpoints.
     *
     * <p>x sets the arm angle (always the solution with the arm angled down), and the elevator makes
     * up the remaining height. The wrist is geared through the arm, so the wrist setpoint is
     * corrected for arm motion. If the target is outside x 3.75 to 19.5 in or y 3 to 60 in, nothing
     * moves and the "IK Positon out of range" alert turns on.
     *
     * @param posTo target end-effector position in inches (x forward, y up)
     * @param wristPos desired wrist angle relative to the ground
     */
    public Command goTo(Translation2d posTo, Rotation2d wristPos) {
        return Commands.defer(
                () -> {
                    if (wristPos == null) {
                        return null;
                    }
                    if (posTo.getX() > 19.5 || posTo.getX() < 3.75 || posTo.getY() < 3 || posTo.getY() > 60) {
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

    /**
     * Re-zeros every mechanism against its hard stop: arm and wrist together, then the elevator, then
     * the wrist again. Run this after power-on, before using any preset.
     */
    public Command zeroAll() {
        return Commands.sequence(
                        Commands.parallel(arm.performZeroingSequence(), wrist.performZeroingSequence()),
                        elevator.performZeroOperation())
                .andThen(wrist.performZeroingSequence());
    }

    /**
     * Forward kinematics for logging: the end-effector position computed from measured elevator and
     * arm positions, in meters.
     */
    @AutoLogOutput(key = "Superstructure/IK")
    private Translation2d calculateIK() {
        Translation2d ik = new Translation2d();
        ik = ik.plus(new Translation2d(9.5, Units.metersToInches(elevator.getPosition()) + 10));
        ik = ik.plus(new Translation2d(
                Math.cos(arm.getPosition().getRadians()) * 10,
                Math.sin(arm.getPosition().getRadians()) * 10));
        ik = ik.times(0.0254);
        return ik;
    }
}
