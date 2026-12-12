package org.team1540.robot.subsystems.Intake;

import org.littletonrobotics.junction.AutoLog;

/** Hardware abstraction for the intake. */
public interface IntakeIO {
    @AutoLog
    class IntakeIOInputs {
        public boolean intakeConnected;
        public double intakeMotorVelocityRPS;
        public double intakeMotorAppliedVolts;
        public double intakeSupplyCurrentAmps;
        public double intakeStatorCurrentAmps;
        public double intakeMotorTempCelsius;
    }

    default void setIntakeVoltage(double voltage) {}

    default void updateInputs(IntakeIOInputs inputs) {}

    default void setBrakeMode(boolean isBrakeMode) {}
}
