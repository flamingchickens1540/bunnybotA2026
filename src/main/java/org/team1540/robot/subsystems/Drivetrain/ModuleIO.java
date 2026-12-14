package org.team1540.robot.subsystems.Drivetrain;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware layer for one swerve module. Every method defaults to doing nothing. Drive values are
 * in radians of wheel rotation; convert to meters with the wheel radius.
 */
public interface ModuleIO {
    /** Module readings, refreshed and logged every loop. The odometry arrays hold high-rate samples. */
    @AutoLog
    class ModuleIOInputs {
        public boolean driveConnected = false;
        public double drivePositionRads = 0.0;
        public double driveVelocityRadPerSec = 0.0;
        public double driveAppliedVolts = 0.0;
        public double driveSupplyCurrentAmps = 0.0;
        public double driveStatorCurrentAmps = 0.0;
        public double driveTempCelsius = 0.0;

        public boolean turnConnected = false;
        public boolean turnEncoderConnected = false;
        public Rotation2d turnAbsolutePosition = Rotation2d.kZero;
        public Rotation2d turnPosition = Rotation2d.kZero;
        public double turnVelocityRadPerSec = 0.0;
        public double turnAppliedVolts = 0.0;
        public double turnSupplyCurrentAmps = 0.0;
        public double turnStatorCurrentAmps = 0.0;
        public double turnTempCelsius = 0.0;

        public double[] odometryTimestamps = new double[] {};
        public double[] odometryDrivePositionsRads = new double[] {};
        public Rotation2d[] odometryTurnPositions = new Rotation2d[] {};
    }

    /** Reads the sensors into {@code inputs}. */
    default void updateInputs(ModuleIOInputs inputs) {}

    /** Runs the drive motor open-loop (volts or amps, depending on the closed-loop output type). */
    default void setDriveOpenLoop(double output) {}

    /** Runs the steer motor open-loop (volts or amps, depending on the closed-loop output type). */
    default void setTurnOpenLoop(double output) {}

    /** Runs the drive motor at a wheel velocity in radians per second. */
    default void setDriveVelocity(double velocityRadPerSec) {}

    /** Steers the module to the given angle. */
    default void setTurnPosition(Rotation2d rotation) {}

    /** Sets brake (true) or coast (false) on the drive and steer motors. */
    default void setBrakeMode(boolean enabled) {}
}
