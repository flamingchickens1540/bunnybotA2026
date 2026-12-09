package org.team1540.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {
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

    // X representing which motor.
    // XConnected
    // XTempCelcius
    // XAppliedVolts
    // XStatorCurrentAmps
    // XSupplyCurrentAmps
    // XPositionMeters
    // XVelocityMPS

    public default void moveTo(double position) {}

    public default void updateInputs(ElevatorIOInputs inputs) {}

    public default void resetPosition(double height) {}

    public default void setVoltage(double volts) {}

    public default void setBrakeMode(boolean isBreakMode) {}

    public default void configPID(double kP, double kI, double kD) {}
    ;

    public default void configFF(double kG, double kV, double kS, double kA) {}
}
