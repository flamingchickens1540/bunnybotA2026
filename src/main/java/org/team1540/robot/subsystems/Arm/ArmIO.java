package org.team1540.robot.subsystems.Arm;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware abstraction layer for the {@link Arm}, following the AdvantageKit IO pattern.
 *
 * <p>Every method has a no-op default, so {@code new ArmIO() {}} gives a dummy implementation for
 * replay or for robots without an arm.
 */
public interface ArmIO {
    /**
     * Sensor data read from the arm each loop. {@link AutoLog} generates
     * {@code ArmIOInputsAutoLogged}, which logs every field under {@code Arm/}.
     */
    @AutoLog
    class ArmIOInputs {
        /** Whether the motor is responding on the CAN bus (debounced). */
        public boolean armConnected;
        /** Measured arm angle (mechanism side). */
        public Rotation2d armPosition;
        /** Measured arm velocity, in mechanism rotations/s. */
        public double armMotorVelocityRPS;
        /** Voltage the motor is applying, in volts. */
        public double armMotorAppliedVolts;
        /** Current drawn from the battery, in amps. */
        public double armSupplyCurrentAmps;
        /** Current through the motor windings, in amps. */
        public double armStatorCurrentAmps;
        /** Motor temperature, in °C. */
        public double armMotorTemp;
        /** Closed-loop position error, in mechanism rotations. */
        public double armPIDError;
    }

    /**
     * Sets the closed-loop PID gains.
     *
     * @param kP proportional gain
     * @param kI integral gain
     * @param kD derivative gain
     */
    default void setArmPID(double kP, double kI, double kD) {}

    /**
     * Sets the feedforward gains.
     *
     * @param kS static-friction feedforward, in volts
     * @param kV velocity feedforward, in volts per rotation/s
     * @param kG gravity feedforward, in volts
     */
    default void setArmFF(double kS, double kV, double kG) {}

    /**
     * Drives the arm toward an angle using closed-loop control.
     *
     * @param rotations the target arm angle
     */
    default void moveToPosition(Rotation2d rotations) {}

    /**
     * Sets the encoder to report the given angle without moving the arm.
     *
     * @param rotations the angle the arm is currently at
     */
    default void zeroToPosition(Rotation2d rotations) {}

    /**
     * Drives the motor with a fixed voltage (open loop).
     *
     * @param voltage output voltage, in volts
     */
    default void setArmVoltage(double voltage) {}

    /**
     * Reads the latest sensor values into {@code inputs}.
     *
     * @param inputs the object to fill in
     */
    default void updateInputs(ArmIOInputs inputs) {}

    /**
     * Sets the motor's neutral mode.
     *
     * @param isBrakeMode {@code true} for brake mode, {@code false} for coast mode
     */
    default void setBrakeMode(boolean isBrakeMode) {}

    default void setSoftwareLimits(boolean state) {}
}
