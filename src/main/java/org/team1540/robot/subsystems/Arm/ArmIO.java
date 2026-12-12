package org.team1540.robot.subsystems.Arm;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

/** Hardware abstraction for the arm. */
public interface ArmIO {
    @AutoLog
    class ArmIOInputs {
        public boolean armConnected;
        public Rotation2d armPosition;
        public double armMotorVelocityRPS;
        public double armMotorAppliedVolts;
        public double armSupplyCurrentAmps;
        public double armStatorCurrentAmps;
        public double armMotorTemp;
        public double armPIDError;
    }

    default void setArmPID(double kP, double kI, double kD) {}

    default void setArmFF(double kS, double kV, double kG) {}

    default void moveToPosition(Rotation2d rotations) {}

    default void zeroToPosition(Rotation2d rotations) {}

    default void setArmVoltage(double voltage) {}

    default void updateInputs(ArmIOInputs inputs) {}

    default void setBrakeMode(boolean isBrakeMode) {}

    default void setSoftwareLimits(boolean state) {}
}
