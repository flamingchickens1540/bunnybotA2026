
package org.team1540.robot.subsystems.wrist;

public class WristConstants {

    // Hardware
    public static final int WRIST_MOTOR_ID = 0; //update

    // Current limits
    public static final double STATOR_CURRENT_LIMIT = 120.0; //update
    public static final double SUPPLY_CURRENT_LIMIT = 40.0; //update

    // Encoder and mechanism
    public static final double GEAR_RATIO = 1.0; //update
    public static final boolean MOTOR_INVERTED = false; //update
    public static final double ENCODER_ZERO_OFFSET_RAD = 0.0; //update

    // Wrist angle limits (radians)
    public static final double MIN_ANGLE_RAD = -Math.PI / 2.0; //update
    public static final double MAX_ANGLE_RAD = Math.PI / 2.0; //update

    // Trapezoidal motion profile
    public static final double MAX_VELOCITY_RAD_PER_SEC = 1.0; //update
    public static final double MAX_ACCELERATION_RAD_PER_SEC_SQUARED = 2.0; //update

    // PID gains
    public static final double kP = 2.0; //update
    public static final double kI = 0.0; //update
    public static final double kD = 0.0; //update

    // Output and tolerance
    public static final double MAX_OUTPUT_VOLTS = 2.0; //update
    public static final double POSITION_TOLERANCE_RAD = 0.03; //update
    public static final double VELOCITY_TOLERANCE_RAD_PER_SEC = 0.05; //update
}
