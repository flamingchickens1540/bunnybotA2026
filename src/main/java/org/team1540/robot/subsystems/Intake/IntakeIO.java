package org.team1540.robot.subsystems.Intake;

import org.littletonrobotics.junction.AutoLog;

/** Hardware layer for the intake. Every method defaults to doing nothing. */
public interface IntakeIO {
    /** Sensor readings, refreshed and logged every loop. */
    @AutoLog
    class IntakeIOInputs {
        public boolean intakeConnected;
        public double intakeMotorVelocityRPS;
        public double intakeMotorAppliedVolts;
        public double intakeSupplyCurrentAmps;
        public double intakeStatorCurrentAmps;
        public double intakeMotorTempCelsius;
    }

    /** Runs the rollers open-loop at the given voltage. Positive pulls an upright cone in. */
    default void setIntakeVoltage(double voltage) {}

    /** Reads the sensors into {@code inputs}. */
    default void updateInputs(IntakeIOInputs inputs) {}

    /** Sets what the motor does with no output: brake (true) or coast (false). */
    default void setBrakeMode(boolean isBrakeMode) {}
}
