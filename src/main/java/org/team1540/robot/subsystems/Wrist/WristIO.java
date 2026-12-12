package org.team1540.robot.subsystems.Wrist;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

/** Hardware abstraction for the wrist. */
public interface WristIO {
    @AutoLog
    class WristIOInputs {
        public boolean wristConnected = true;
        public Rotation2d wristPosition;
        public double wristMotorVelocityRPS;
        public double wristMotorAppliedVolts;
        public double wristSupplyCurrentAmps;
        public double wristStatorCurrentAmps;
        public double wristMotorTemp;
        public double wristPIDError;
    }

    default void setWristPID(double kP, double kI, double kD) {}

    default void setWristFF(double kS, double kV, double kG) {}

    default void moveToPosition(Rotation2d rotations) {}

    default void zeroToPosition(Rotation2d rotations) {}

    default void setWristVoltage(double voltage) {}

    default void updateInputs(WristIOInputs inputs) {}

    default void setBrakeMode(boolean isBrakeMode) {}

    default void setSoftwareLimits(boolean state) {}
}
