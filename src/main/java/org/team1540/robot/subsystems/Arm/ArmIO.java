package org.team1540.robot.subsystems.Arm;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware layer for the arm. Arm only talks to hardware through this interface, so a
 * real, simulated, or empty implementation can be swapped in. Every method defaults to doing
 * nothing. Angles are arm angles, after gearing.
 */
public interface ArmIO {
    /** Sensor readings, refreshed and logged every loop. */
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

    /** Replaces the closed-loop PID gains. */
    default void setArmPID(double kP, double kI, double kD) {}

    /** Replaces the feedforward gains: static friction, velocity, and gravity, in volts. */
    default void setArmFF(double kS, double kV, double kG) {}

    /** Starts a Motion Magic move to the given angle. */
    default void moveToPosition(Rotation2d rotations) {}

    /** Tells the encoder it is now at the given angle. Does not move anything. */
    default void zeroToPosition(Rotation2d rotations) {}

    /** Runs the motor open-loop at the given voltage. */
    default void setArmVoltage(double voltage) {}

    /** Reads the sensors into {@code inputs}. */
    default void updateInputs(ArmIOInputs inputs) {}

    /** Sets what the motor does with no output: brake (true) or coast (false). */
    default void setBrakeMode(boolean isBrakeMode) {}

    /** Turns the motor controller's forward and reverse soft limits on or off. */
    default void setSoftwareLimits(boolean state) {}
}
