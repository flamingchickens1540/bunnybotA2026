package org.team1540.robot.subsystems.Wrist;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware layer for the wrist. Wrist only talks to hardware through this interface, so a
 * real, simulated, or empty implementation can be swapped in. Every method defaults to doing
 * nothing. Angles are wrist angles, after gearing.
 */
public interface WristIO {
    /** Sensor readings, refreshed and logged every loop. */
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

    /** Replaces the closed-loop PID gains. */
    default void setWristPID(double kP, double kI, double kD) {}

    /** Replaces the feedforward gains: static friction, velocity, and gravity, in volts. */
    default void setWristFF(double kS, double kV, double kG) {}

    /** Starts a Motion Magic move to the given angle. */
    default void moveToPosition(Rotation2d rotations) {}

    /** Tells the encoder it is now at the given angle. Does not move anything. */
    default void zeroToPosition(Rotation2d rotations) {}

    /** Runs the motor open-loop at the given voltage. */
    default void setWristVoltage(double voltage) {}

    /** Reads the sensors into {@code inputs}. */
    default void updateInputs(WristIOInputs inputs) {}

    /** Sets what the motor does with no output: brake (true) or coast (false). */
    default void setBrakeMode(boolean isBrakeMode) {}

    /** Turns the motor controller's forward and reverse soft limits on or off. */
    default void setSoftwareLimits(boolean state) {}
}
