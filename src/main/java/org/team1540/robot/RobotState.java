package org.team1540.robot;

import static org.team1540.robot.subsystems.Vision.VisionConstants.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.subsystems.Drivetrain.DrivetrainConstants;
import org.team1540.robot.subsystems.Vision.VisionIO;

/**
 * Single shared estimate of where the robot is on the field and how fast it is moving. The
 * drivetrain feeds it wheel odometry and gyro data, and vision feeds it AprilTag pose estimates.
 * Access it with {@link #getInstance()}.
 */
public class RobotState {
    private static RobotState instance = null;

    /** @return the shared instance, created on first use */
    public static RobotState getInstance() {
        if (instance == null) instance = new RobotState();
        return instance;
    }

    private Rotation2d lastGyroRotation = Rotation2d.kZero;
    private SwerveModulePosition[] lastModulePositions = new SwerveModulePosition[] {
        new SwerveModulePosition(), new SwerveModulePosition(), new SwerveModulePosition(), new SwerveModulePosition()
    };
    private ChassisSpeeds lastVelocity = new ChassisSpeeds();

    private final SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(DrivetrainConstants.getModuleTranslations());
    private final SwerveDrivePoseEstimator poseEstimator =
            new SwerveDrivePoseEstimator(kinematics, lastGyroRotation, lastModulePositions, Pose2d.kZero);

    private final Timer poseResetTimer = new Timer();

    private final TimeInterpolatableBuffer<Pose2d> poseBuffer = TimeInterpolatableBuffer.createBuffer(0.5);

    private final Field2d field = new Field2d();
    private Pose2d[] activeTrajectory;

    /** @return swerve kinematics built from the module positions in TunerConstants */
    public SwerveDriveKinematics getKinematics() {
        return kinematics;
    }

    /**
     * Adds one odometry sample to the pose estimator.
     *
     * @param modulePositions wheel distance and angle for each module, in FL, FR, BL, BR order
     * @param gyroAngle robot yaw at the time of the sample
     * @param timestamp FPGA time of the sample, in seconds
     */
    public void addOdometryObservation(SwerveModulePosition[] modulePositions, Rotation2d gyroAngle, double timestamp) {
        lastModulePositions = modulePositions;
        lastGyroRotation = gyroAngle;

        poseEstimator.updateWithTime(timestamp, gyroAngle, modulePositions);
        poseBuffer.addSample(timestamp, poseEstimator.getEstimatedPosition());
        field.setRobotPose(getEstimatedPose());
    }

    /** @return best estimate of the robot's field pose, combining odometry and vision */
    @AutoLogOutput(key = "Odometry/EstimatedPose")
    public Pose2d getEstimatedPose() {
        return poseEstimator.getEstimatedPosition();
    }

    /** @return heading of the estimated pose */
    public Rotation2d getRobotHeading() {
        return getEstimatedPose().getRotation();
    }

    /** @param velocity latest measured robot-relative chassis speeds */
    public void addVelocityObservation(ChassisSpeeds velocity) {
        lastVelocity = velocity;
    }

    /** @return latest measured chassis speeds, robot-relative */
    @AutoLogOutput(key = "Odometry/RobotVelocity")
    public ChassisSpeeds getRobotVelocity() {
        return lastVelocity;
    }

    /** @return latest measured chassis speeds, rotated into field coordinates */
    @AutoLogOutput(key = "Odometry/FieldRelativeVelocity")
    public ChassisSpeeds getFieldRelativeVelocity() {
        return ChassisSpeeds.fromRobotRelativeSpeeds(lastVelocity, getRobotHeading());
    }

    /** @return translational speed in meters per second, ignoring rotation */
    @AutoLogOutput(key = "Odometry/RobotSpeedMPS")
    public double getRobotSpeedMPS() {
        return Math.hypot(lastVelocity.vxMetersPerSecond, lastVelocity.vyMetersPerSecond);
    }

    /** Shows a trajectory on the field widget and in the log. */
    public void setActiveTrajectory(Pose2d... trajectory) {
        activeTrajectory = trajectory;
        field.getObject("trajectory").setPoses(trajectory);
        Logger.recordOutput("Odometry/Trajectory/Current", trajectory);
    }

    /** Removes the trajectory shown by {@link #setActiveTrajectory}. */
    public void clearActiveTrajectory() {
        activeTrajectory = null;
        field.getObject("trajectory").setPoses();
        Logger.recordOutput("Odometry/Trajectory/Current", new Pose2d[0]);
    }

    /**
     * Pose estimate with the data needed to weight it. Not used yet; vision currently passes
     * {@link VisionIO.PoseObservation} instead.
     */
    public record PoseObservation(
            Pose3d estimatedPoseMeters,
            int numTagsSeen,
            double avgTagDistance,
            double timestampSecs,
            double ambiguity) {}

    /**
     * Adds a vision pose estimate if it passes the sanity checks. Estimates are trusted less the
     * farther away the tags are and the fewer tags were seen. Rotation from a single tag is ignored
     * while enabled. Measurements are also ignored for 0.1 s after a pose reset.
     *
     * @param visionPose estimate from one camera
     * @return true if the estimate was used
     */
    public boolean addVisionMeasurement(VisionIO.PoseObservation visionPose) {
        if (shouldAcceptVision(visionPose) && poseResetTimer.hasElapsed(0.1)) {
            poseEstimator.addVisionMeasurement(
                    visionPose.poseMeters().toPose2d(),
                    visionPose.timeStampSecs(),
                    getStdDevs(visionPose, XY_STD_DEV_COEFF, ROT_STD_DEV_COEFF));
            return true;
        }
        return false;
    }

    /** Standard deviations (x, y, rotation) that scale with tag distance squared over tag count. */
    private Matrix<N3, N1> getStdDevs(VisionIO.PoseObservation poseObservation, double xyCoeff, double rotCoeff) {
        double xyStdDev = xyCoeff * Math.pow(poseObservation.avgTagDistance(), 2.0) / poseObservation.numTagsSeen();
        double rotStdDev = rotCoeff * Math.pow(poseObservation.avgTagDistance(), 2.0) / poseObservation.numTagsSeen();
        return VecBuilder.fill(
                xyStdDev,
                xyStdDev,
                DriverStation.isEnabled() && poseObservation.numTagsSeen() <= 1 ? Double.POSITIVE_INFINITY : rotStdDev);
    }

    /** Rejects estimates with too few tags, high ambiguity, or a pose off the field or in the air. */
    private boolean shouldAcceptVision(VisionIO.PoseObservation poseObservation) {
        Pose3d estimatedPose = poseObservation.poseMeters();
        return poseObservation.numTagsSeen() >= MIN_ACCEPTED_NUM_TAGS // Must see sufficient tags
                && (poseObservation.numTagsSeen() > 1
                        || poseObservation.ambiguity() < MAX_AMBIGUITY) // Must be multiple tags or low ambiguity
                // Must be within field roughly
                && estimatedPose.getX() >= -MAX_OUTSIDE_OF_FIELD_TOLERANCE
                && estimatedPose.getX() <= FieldConstants.fieldLength + MAX_OUTSIDE_OF_FIELD_TOLERANCE
                && estimatedPose.getY() >= -MAX_OUTSIDE_OF_FIELD_TOLERANCE
                && estimatedPose.getY() <= FieldConstants.fieldWidth + MAX_OUTSIDE_OF_FIELD_TOLERANCE
                // Must not be actively flying
                && Math.abs(estimatedPose.getZ()) <= MAX_ROBOT_Z_TOLERANCE;
    }

    /** Logs the pose a trajectory follower is currently aiming for. */
    public void setTrajectoryTarget(Pose2d target) {
        Logger.recordOutput("Odometry/Trajectory/TargetPose", target);
    }
}
