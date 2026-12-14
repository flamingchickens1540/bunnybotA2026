package org.team1540.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware layer for the elevator. Every method defaults to doing nothing. Positions are meters of
 * carriage travel; velocities are meters per second.
 */
public interface ElevatorIO {
    /** Sensor readings for both motors, refreshed and logged every loop. Only the leader reports position. */
    @AutoLog
    class ElevatorIOInputs {
        public double rightVelocityMPS;
        public boolean rightConnected;
        public double rightTempCelsius;
        public double rightStatorCurrentAmps;
        public double rightSupplyCurrentAmps;
        public double rightAppliedVolts;
        public double rightPositionMeters;

        public double leftVelocityMPS;
        public boolean leftConnected;
        public double leftTempCelsius;
        public double leftStatorCurrentAmps;
        public double leftSupplyCurrentAmps;
        public double leftAppliedVolts;
    }

    /** Starts a Motion Magic move to the given height in meters. */
    public default void moveTo(double position) {}

    /** Reads the sensors into {@code inputs}. */
    public default void updateInputs(ElevatorIOInputs inputs) {}

    /** Tells both encoders they are at the given height. Does not move anything. */
    public default void resetPosition(double height) {}

    /** Runs the motors open-loop at the given voltage. */
    public default void setVoltage(double volts) {}

    /** Sets what the motors do with no output: brake (true) or coast (false). */
    public default void setBrakeMode(boolean isBreakMode) {}

    /** Replaces the closed-loop PID gains. */
    public default void configPID(double kP, double kI, double kD) {}
    ;

    /** Replaces the feedforward gains: gravity, velocity, static friction, and acceleration. */
    public default void configFF(double kG, double kV, double kS, double kA) {}
}
