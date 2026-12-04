package org.team1540.robot.subsystems.ExampleSubsystem;

import org.littletonrobotics.junction.AutoLog;

/** Hardware abstraction layer for the {@link ExampleSubsystem} template (AdvantageKit IO pattern). */
public interface ExampleIO {
    /** Sensor data read each loop. {@link AutoLog} generates {@code ExampleInputsAutoLogged}. */
    @AutoLog
    class ExampleInputs {
        /** Whether the motor is responding on the CAN bus. */
        public boolean exampleMotorConnected = true;
        /** Current through the motor windings, in amps. */
        public double exampleMotorStatorCurrentAmps = 0.0;
        /** Current drawn from the battery, in amps. */
        public double exampleMotorSupplyCurrentAmps = 0.0;
        /** Motor temperature, in °C. */
        public double exampleMotorTempCelsius = 0.0;
    }

    /**
     * Reads the latest sensor values into {@code inputs}.
     *
     * @param inputs the object to fill in
     */
    default void updateInputs(ExampleInputs inputs) {}

    /**
     * Drives the motor with a fixed voltage (open loop).
     *
     * @param voltage output voltage, in volts
     */
    default void setExampleMotorVoltage(double voltage) {}
}
