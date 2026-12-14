package org.team1540.robot.subsystems.Drivetrain;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import org.littletonrobotics.junction.Logger;

/**
 * One swerve module: a drive motor, a steer motor, and a steer encoder. Converts between wheel
 * units (meters) and motor units (radians) and raises alerts when hardware disconnects.
 */
public class Module {
    /** Where the module sits on the robot. {@code index} is its slot in module arrays. */
    public enum MountPosition {
        FL(0),
        FR(1),
        BL(2),
        BR(3);

        public final int index;

        MountPosition(int index) {
            this.index = index;
        }
    }

    private final ModuleIO io;
    private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
    private final MountPosition mountPosition;
    private final SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants;

    private final Alert driveDisconnectedAlert;
    private final Alert turnDisconnectedAlert;
    private final Alert turnEncoderDisconnectedAlert;
    private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

    /**
     * @param io hardware layer for this module
     * @param mountPosition where the module is on the robot, used in log keys and alerts
     * @param constants module constants from TunerConstants (wheel radius and so on)
     */
    public Module(
            ModuleIO io,
            MountPosition mountPosition,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants) {
        this.io = io;
        this.mountPosition = mountPosition;
        this.constants = constants;
        driveDisconnectedAlert =
                new Alert("Disconnected drive motor on " + mountPosition + " module.", AlertType.kError);
        turnDisconnectedAlert =
                new Alert("Disconnected steer motor on " + mountPosition + " module.", AlertType.kError);
        turnEncoderDisconnectedAlert =
                new Alert("Disconnected steer encoder on " + mountPosition + " module.", AlertType.kWarning);
    }

    /**
     * Reads and logs sensors and converts this loop's odometry samples to module positions. Called by
     * {@link Drivetrain#periodic()} while it holds the odometry lock.
     */
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Drivetrain/" + mountPosition + "Module", inputs);

        // Calculate positions for odometry
        int sampleCount = inputs.odometryTimestamps.length; // All signals are sampled together
        odometryPositions = new SwerveModulePosition[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            double positionMeters = inputs.odometryDrivePositionsRads[i] * constants.WheelRadius;
            Rotation2d angle = inputs.odometryTurnPositions[i];
            odometryPositions[i] = new SwerveModulePosition(positionMeters, angle);
        }

        // Update alerts
        driveDisconnectedAlert.set(!inputs.driveConnected);
        turnDisconnectedAlert.set(!inputs.turnConnected);
        turnEncoderDisconnectedAlert.set(!inputs.turnEncoderConnected);
    }

    /**
     * Drives the module toward a target speed and angle. The state is changed in place: it is flipped
     * if that means less steering, and speed is scaled down while the module is still turning.
     */
    public void runSetpoint(SwerveModuleState state) {
        // Optimize velocity setpoint
        state.optimize(getTurnAngle());
        state.cosineScale(inputs.turnPosition);

        // Apply setpoints
        io.setDriveVelocity(state.speedMetersPerSecond / constants.WheelRadius);
        io.setTurnPosition(state.angle);
    }

    /** Points the module forward and runs the drive motor open-loop, for characterization. */
    public void runCharacterization(double output) {
        io.setDriveOpenLoop(output);
        io.setTurnPosition(Rotation2d.kZero);
    }

    /** Disables all outputs to motors. */
    public void stop() {
        io.setDriveOpenLoop(0.0);
        io.setTurnOpenLoop(0.0);
    }

    /** Returns the current turn angle of the module. */
    public Rotation2d getTurnAngle() {
        return inputs.turnPosition;
    }

    /** Returns the current drive position of the module in meters. */
    public double getDrivePositionMeters() {
        return inputs.drivePositionRads * constants.WheelRadius;
    }

    /** Returns the current drive velocity of the module in meters per second. */
    public double getDriveVelocityMetersPerSec() {
        return inputs.driveVelocityRadPerSec * constants.WheelRadius;
    }

    /** Returns the module position (turn angle and drive position). */
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(getDrivePositionMeters(), getTurnAngle());
    }

    /** Returns the module state (turn angle and drive velocity). */
    public SwerveModuleState getState() {
        return new SwerveModuleState(getDriveVelocityMetersPerSec(), getTurnAngle());
    }

    /** Returns the module positions received this cycle. */
    public SwerveModulePosition[] getOdometryPositions() {
        return odometryPositions;
    }

    /** Returns the timestamps of the samples received this cycle. */
    public double[] getOdometryTimestamps() {
        return inputs.odometryTimestamps;
    }

    /** Returns the drive position in radians, for wheel radius characterization. */
    public double getWheelRadiusCharacterizationPosition() {
        return inputs.drivePositionRads;
    }

    /** Returns the module velocity in rotations/sec (Phoenix native units). */
    public double getFFCharacterizationVelocity() {
        return Units.radiansToRotations(inputs.driveVelocityRadPerSec);
    }

    /** Sets brake (true) or coast (false) on both motors. */
    public void setBrakeMode(boolean enabled) {
        io.setBrakeMode(enabled);
    }
}
