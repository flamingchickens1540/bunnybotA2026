package org.team1540.robot.subsystems.Drivetrain;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.CANBus;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import org.team1540.robot.generated.TunerConstants;

/** Drivetrain values derived from {@link TunerConstants}. Change module setup in TunerConstants, not here. */
public class DrivetrainConstants {
    /** How many times per second odometry is sampled, in Hz. */
    public static final double ODOMETRY_FREQUENCY = 250.0;
    /** CAN bus the drivetrain devices are on. */
    public static final CANBus CAN_BUS = TunerConstants.kCANBus;

    /** Distance from robot center to the farthest module, in meters. */
    public static final double DRIVEBASE_RADIUS = Math.max(
            Math.max( // We do Math.max to account for robots that aren't perfect squares
                    Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
                    Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
            Math.max(
                    Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
                    Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

    /** Top wheel speed at 12 V, in meters per second. */
    public static final double MAX_LINEAR_SPEED_MPS = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    /** Top rotation speed, in radians per second. */
    public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = MAX_LINEAR_SPEED_MPS / DRIVEBASE_RADIUS;
    /** Top module steering speed, in radians per second. */
    public static final double MAX_STEER_SPEED_RAD_PER_SEC =
            DCMotor.getFalcon500Foc(1).withReduction(TunerConstants.FrontLeft.SteerMotorGearRatio).freeSpeedRadPerSec;

    /** Wheel coefficient of friction against the carpet. */
    public static final double WHEEL_COF = 1.4;

    /** @return each module's position from robot center in meters, in FL, FR, BL, BR order */
    public static Translation2d[] getModuleTranslations() {
        return new Translation2d[] {
            new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
            new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
            new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
            new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY),
        };
    }
}
