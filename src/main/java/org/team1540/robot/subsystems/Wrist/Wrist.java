package org.team1540.robot.subsystems.Wrist;

import edu.wpi.first.math.geometry.Rotation2d;
import org.team1540.robot.util.LoggedTunableNumber;

import java.util.function.DoubleSupplier;

public class Wrist {
    public enum WristState {
        STOW(new LoggedTunableNumber("Wrist/Setpoints/Stow", 0)),
        INTAKE_UPRIGHT(new LoggedTunableNumber("Wrist/Setpoints/IntakeStandingDegrees", 30)),
        INTAKE_TIPPED(new LoggedTunableNumber("Wrist/Setpoints/IntakeTippedDegrees", 70)),
        INTAKE_UPRIGHT_INVERTED(new LoggedTunableNumber("Wrist/Setpoints/IntakeUprightInvertedDegrees", 190));

        private final DoubleSupplier positionDegrees;

        WristState(DoubleSupplier positionDegrees) {
            this.positionDegrees = positionDegrees;
        }

        public Rotation2d position() {
            return Rotation2d.fromDegrees(positionDegrees.getAsDouble());
        }
    }
}
