package org.team1540.robot.subsystems.Drivetrain;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

/** Hardware layer for the gyro. Every method defaults to doing nothing. */
public interface GyroIO {
    /** Gyro readings, refreshed and logged every loop. */
    @AutoLog
    class GyroIOInputs {
        public boolean connected = false;
        public Rotation2d yawPosition = Rotation2d.kZero;
        /** Timestamps of the high-rate yaw samples since last loop, in seconds. */
        public double[] odometryYawTimestamps = new double[] {};
        /** High-rate yaw samples since last loop, matching the timestamps. */
        public Rotation2d[] odometryYawPositions = new Rotation2d[] {};
        public double yawVelocityRadPerSec = 0.0;
    }

    /** Reads the gyro into {@code inputs}. */
    default void updateInputs(GyroIOInputs inputs) {}
}
