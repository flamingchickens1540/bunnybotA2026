package org.team1540.robot.subsystems.Intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {
    @AutoLog
    class IntakeIOInputs {
        public boolean intakeConnected;
        // intake motor velocity in rotations per second
        public double intakeMotorVelocityRPS;
        public double intakeMotorAppliedVolts;
        public double intakeSupplyCurrentAmps;
        public double intakeStatorCurrentAmps;
        public double intakeMotorTempCelsius;
    }

    default void setIntakeVoltage(double voltage) {}

    default void updateInputs(IntakeIOInputs inputs) {}
    // to switch motor from brake mode to coast mode (or vice versa)
    default void setBrakeMode(boolean isBrakeMode) {}
}
