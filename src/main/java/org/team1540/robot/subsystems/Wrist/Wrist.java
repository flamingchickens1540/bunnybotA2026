package org.team1540.robot.subsystems.Wrist;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.team1540.robot.subsystems.Arm.Arm;
import org.team1540.robot.subsystems.Arm.ArmConstants;
import org.team1540.robot.util.LoggedTunableNumber;

public class Wrist {
    public enum WristState {
        STOW(new LoggedTunableNumber("Wrist/Setpoints/Stow", 90)),
        STOW_CONE(new LoggedTunableNumber("Wrist/Setpoints/StowCone",110)),
        STOW_CONE_INVERTED(new LoggedTunableNumber("Wrist/Setpoints/StowConeInverted",280)),
        INTAKE_UPRIGHT(new LoggedTunableNumber("Wrist/Setpoints/IntakeStandingDegrees", 30)),
        INTAKE_TIPPED(new LoggedTunableNumber("Wrist/Setpoints/IntakeTippedDegrees", 70)),
        INTAKE_UPRIGHT_INVERTED(new LoggedTunableNumber("Wrist/Setpoints/IntakeUprightInvertedDegrees", 210));

        private final DoubleSupplier positionDegrees;

        WristState(DoubleSupplier positionDegrees) {
            this.positionDegrees = positionDegrees;
        }

        public Rotation2d position() {
            return Rotation2d.fromDegrees(positionDegrees.getAsDouble());
        }
    }

    public Command commandMoveToPosition(Rotation2d position) {
        return Commands.print("Nada");
    }

    public Command commandMoveToState(WristState state) {
        return commandMoveToPosition(state.position());
    }

}
