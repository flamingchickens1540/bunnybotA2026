package org.team1540.robot.subsystems.Wrist;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.function.DoubleSupplier;
import org.team1540.robot.util.LoggedTunableNumber;

/**
 * Wrist subsystem, which pivots the intake at the end of the arm. <b>Stub:</b> it has no hardware
 * IO yet. Position reads return 0° and move commands only print a placeholder message.
 */
public class Wrist {
    /**
     * Preset wrist angles used by the {@link org.team1540.robot.subsystems.Superstructure}.
     *
     * <p>Each angle is a {@link LoggedTunableNumber} in degrees, so it can be adjusted from the
     * dashboard under {@code Wrist/Setpoints/...} while tuning.
     */
    public enum WristState {
        // Stow States
        /** Stowed with no game piece. Default 100°. */
        STOW(new LoggedTunableNumber("Wrist/Setpoints/Stow", 100)),
        /** Stowed holding a cone picked up normally. Default 110°. */
        STOW_CONE(new LoggedTunableNumber("Wrist/Setpoints/StowCone", 110)),
        /** Stowed holding a cone picked up inverted. Default 280°. */
        STOW_CONE_INVERTED(new LoggedTunableNumber("Wrist/Setpoints/StowConeInverted", 280)),

        // Intake States
        /** Intaking a cone lying on its side. Default 70°. */
        INTAKE_TIPPED(new LoggedTunableNumber("Wrist/Setpoints/IntakeTippedDegrees", 70)),
        /** Intaking a standing cone. Default 30°. */
        INTAKE_UPRIGHT(new LoggedTunableNumber("Wrist/Setpoints/IntakeStandingDegrees", 30)),
        /** Intaking a standing cone from the inverted side. Default 210°. */
        INTAKE_UPRIGHT_INVERTED(new LoggedTunableNumber("Wrist/Setpoints/IntakeUprightInvertedDegrees", 210)),

        // Score States
        /** Scoring a cone held normally. Default 30°. */
        SCORE_NORMAL(new LoggedTunableNumber("Wrist/Setpoints/IntakeStandingDegrees", 30)),
        /** Scoring a cone held inverted. Default 210°. */
        SCORE_INVERTED(new LoggedTunableNumber("Wrist/Setpoints/IntakeUprightInvertedDegrees", 210));


        /** Supplies this state's target angle, in degrees. */
        private final DoubleSupplier positionDegrees;

        /**
         * Creates a wrist state.
         *
         * @param positionDegrees supplier of the target angle, in degrees
         */
        WristState(DoubleSupplier positionDegrees) {
            this.positionDegrees = positionDegrees;
        }

        /**
         * Returns the current target angle of this state.
         *
         * @return the target wrist angle, re-read from its tunable value on every call
         */
        public Rotation2d position() {
            return Rotation2d.fromDegrees(positionDegrees.getAsDouble());
        }
    }

    /**
     * Returns the measured wrist angle. <b>Placeholder:</b> it always returns 0°.
     *
     * @return the wrist angle
     */
    public Rotation2d getPosition() {
        return new Rotation2d();
    }

    /**
     * Creates a command that moves the wrist to an absolute angle. <b>Placeholder:</b> it currently
     * only prints {@code "Nada"}.
     *
     * @param position the target wrist angle
     * @return the move command
     */
    public Command commandMoveToPosition(Rotation2d position) {
        return Commands.print("Nada");
    }

    /**
     * Creates a command that moves the wrist to a preset {@link WristState}.
     *
     * @param state the preset to move to
     * @return the move command
     * @see #commandMoveToPosition(Rotation2d)
     */
    public Command commandMoveToState(WristState state) {
        return commandMoveToPosition(state.position());
    }
}
