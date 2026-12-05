package org.team1540.robot.subsystems.Wrist;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;
import org.team1540.robot.util.LoggedTunableNumber;

public class Wrist extends SubsystemBase {
    public enum WristState {
        STOW(new LoggedTunableNumber("Wrist/Setpoints/Stow", 100)),
        STOW_CONE(new LoggedTunableNumber("Wrist/Setpoints/StowCone", 110)),
        STOW_CONE_INVERTED(new LoggedTunableNumber("Wrist/Setpoints/StowConeInverted", 280)),

        INTAKE_TIPPED(new LoggedTunableNumber("Wrist/Setpoints/IntakeTippedDegrees", 70)),
        INTAKE_UPRIGHT(new LoggedTunableNumber("Wrist/Setpoints/IntakeStandingDegrees", 30)),
        INTAKE_UPRIGHT_INVERTED(new LoggedTunableNumber("Wrist/Setpoints/IntakeUprightInvertedDegrees", 210)),

        SCORE_NORMAL(new LoggedTunableNumber("Wrist/Setpoints/IntakeStandingDegrees", 30)),
        SCORE_INVERTED(new LoggedTunableNumber("Wrist/Setpoints/IntakeUprightInvertedDegrees", 210));

        private final DoubleSupplier positionDegrees;

        WristState(DoubleSupplier positionDegrees) {
            this.positionDegrees = positionDegrees;
        }

        public Rotation2d position() {
            return Rotation2d.fromDegrees(positionDegrees.getAsDouble());
        }
    }

    public Rotation2d getPosition() {
        return new Rotation2d();
    }

    public Command commandMoveToPosition(Rotation2d position) {
        return Commands.print("Nada");
    }

    public Command commandMoveToState(WristState state) {
        return commandMoveToPosition(state.position());
    }
}
