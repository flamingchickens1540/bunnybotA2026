package org.team1540.robot;

import static org.team1540.robot.subsystems.Vision.VisionConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import java.util.Optional;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.commands.AutoAlignCommands;
import org.team1540.robot.subsystems.Drivetrain.DrivetrainConstants;
import org.team1540.robot.subsystems.Vision.VisionIO;
import org.team1540.robot.util.LoggedTunableNumber;

public class RobotState {
    private static RobotState instance = null;

    public static RobotState getInstance() {
        if (instance == null) instance = new RobotState();
        return instance;
    }

    private RobotState() {
        poseResetTimer.start();
    }

    public record SingleTagPoseEstimate(Pose2d pose, double distance, double timestamp) {}

    private final SingleTagPoseEstimate[] singleTagPoses = new SingleTagPoseEstimate[FieldConstants.aprilTagCount];

    private Rotation2d lastGyroRotation = Rotation2d.kZero;
    private SwerveModulePosition[] lastModulePositions = new SwerveModulePosition[] {
        new SwerveModulePosition(), new SwerveModulePosition(), new SwerveModulePosition(), new SwerveModulePosition()
    };
    private ChassisSpeeds lastVelocity = new ChassisSpeeds();

    private final SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(DrivetrainConstants.getModuleTranslations());
    private final SwerveDrivePoseEstimator poseEstimator =
            new SwerveDrivePoseEstimator(kinematics, lastGyroRotation, lastModulePositions, Pose2d.kZero);

    // Wheels + gyro only, never corrected by vision. Single-tag poses are moved forward from the moment the camera
    // took the picture to now by how far odometry says the robot moved in between. Using the fused estimate for that
    // would also add in any vision corrections that happened in between, which aren't robot motion.
    private final SwerveDriveOdometry odometry =
            new SwerveDriveOdometry(kinematics, lastGyroRotation, lastModulePositions, Pose2d.kZero);

    private final Timer poseResetTimer = new Timer();

    // Must cover timeToDiscardSingleTagObservation, otherwise old lookups silently return the oldest sample
    private final TimeInterpolatableBuffer<Pose2d> odometryBuffer = TimeInterpolatableBuffer.createBuffer(2.0);

    private final Field2d field = new Field2d();
    private Pose2d[] activeTrajectory;

    public SwerveDriveKinematics getKinematics() {
        return kinematics;
    }

    public void addOdometryObservation(SwerveModulePosition[] modulePositions, Rotation2d gyroAngle, double timestamp) {
        lastModulePositions = modulePositions;
        lastGyroRotation = gyroAngle;

        poseEstimator.updateWithTime(timestamp, gyroAngle, modulePositions);
        odometryBuffer.addSample(timestamp, odometry.update(gyroAngle, modulePositions));
        field.setRobotPose(getEstimatedPose());
        Logger.recordOutput("Odometry/poseEstimate", getEstimatedPose());
    }

    private static final LoggedTunableNumber tagPoseMinBlendDistanceMeters =
            new LoggedTunableNumber("Odometry/TagPoseMinBlendDistanceMeters", Units.inchesToMeters(24.0));
    private static final LoggedTunableNumber tagPoseMaxBlendDistanceMeters =
            new LoggedTunableNumber("Odometry/TagPoseMaxBlendDistanceMeters", Units.inchesToMeters(36.0));

    public Pose2d getPoseWhileAligning(AutoAlignCommands.ScoringTagLocation tag) {
        Logger.recordOutput("AutoAlign/localization", false);
        Optional<Pose2d> singleTagPose = getSingleTagPose(tag.tagID);
        if (singleTagPose.isEmpty()) return getEstimatedPose();

        Logger.recordOutput("AutoAlign/localization", true);

        Pose2d tagPose = FieldConstants.aprilTagLayout
                .getTagPose(tag.tagID)
                .orElse(Pose3d.kZero)
                .toPose2d();
        double t = MathUtil.clamp(
                (getEstimatedPose().getTranslation().getDistance(tagPose.getTranslation())
                                - tagPoseMinBlendDistanceMeters.get())
                        / (tagPoseMaxBlendDistanceMeters.get() - tagPoseMinBlendDistanceMeters.get()),
                0.0,
                1.0);
        return getEstimatedPose().interpolate(singleTagPose.get(), 1.0 - t);
    }

    @AutoLogOutput(key = "Odometry/EstimatedPose")
    public Pose2d getEstimatedPose() {
        return poseEstimator.getEstimatedPosition();
    }

    public Rotation2d getRobotHeading() {
        return getEstimatedPose().getRotation();
    }

    public void addVelocityObservation(ChassisSpeeds velocity) {
        lastVelocity = velocity;
    }

    @AutoLogOutput(key = "Odometry/RobotVelocity")
    public ChassisSpeeds getRobotVelocity() {
        return lastVelocity;
    }

    @AutoLogOutput(key = "Odometry/FieldRelativeVelocity")
    public ChassisSpeeds getFieldRelativeVelocity() {
        return ChassisSpeeds.fromRobotRelativeSpeeds(lastVelocity, getRobotHeading());
    }

    @AutoLogOutput(key = "Odometry/RobotSpeedMPS")
    public double getRobotSpeedMPS() {
        return Math.hypot(lastVelocity.vxMetersPerSecond, lastVelocity.vyMetersPerSecond);
    }

    public void setActiveTrajectory(Pose2d... trajectory) {
        activeTrajectory = trajectory;
        field.getObject("trajectory").setPoses(trajectory);
        Logger.recordOutput("Odometry/Trajectory/Current", trajectory);
    }

    public void clearActiveTrajectory() {
        activeTrajectory = null;
        field.getObject("trajectory").setPoses();
        Logger.recordOutput("Odometry/Trajectory/Current", new Pose2d[0]);
    }

    public record PoseObservation(
            Pose3d estimatedPoseMeters,
            int numTagsSeen,
            double avgTagDistance,
            double timestampSecs,
            double ambiguity) {}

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

    public void addSingleTagMeasurement(VisionIO.SingleTagObservation observation) {
        int tagIndex = observation.id() - 1;
        if (tagIndex < 0 || tagIndex >= singleTagPoses.length) return;

        // Skip if measurement is not the most recent
        if (singleTagPoses[tagIndex] != null && singleTagPoses[tagIndex].timestamp() >= observation.timeStampSecs()) {
            return;
        }

        Optional<Pose3d> tagPose = FieldConstants.aprilTagLayout.getTagPose(observation.id());
        if (tagPose.isEmpty()) return;

        // Robot heading when the picture was taken
        Optional<Pose2d> poseAtCaptureTime = poseEstimator.sampleAt(observation.timeStampSecs());
        if (poseAtCaptureTime.isEmpty()) {
            return;
        }

        Rotation2d robotRotation = poseAtCaptureTime.get().getRotation();

        Pose3d robotToCameraPose = Pose3d.kZero.transformBy(observation.robotToCamera());

        Translation2d cameraToTagTranslation = new Pose3d(
                        Translation3d.kZero,
                        new Rotation3d(
                                0.0,
                                -observation.pitch().getRadians(),
                                -observation.yaw().getRadians()))
                .transformBy(new Transform3d(observation.distanceMeters(), 0, 0, Rotation3d.kZero))
                .getTranslation()
                .rotateBy(new Rotation3d(
                        0, observation.robotToCamera().getRotation().getY(), 0))
                .toTranslation2d();
        Rotation2d cameraToTagRotation =
                robotRotation.plus(robotToCameraPose.toPose2d().getRotation().plus(cameraToTagTranslation.getAngle()));
        Translation2d fieldToCameraTranslation = new Pose2d(
                        tagPose.get().toPose2d().getTranslation(), cameraToTagRotation.plus(Rotation2d.k180deg))
                .transformBy(new Transform2d(cameraToTagTranslation.getNorm(), 0.0, Rotation2d.kZero))
                .getTranslation();
        Pose2d robotPose = new Pose2d(
                        fieldToCameraTranslation,
                        robotRotation.plus(robotToCameraPose.toPose2d().getRotation()))
                .transformBy(new Transform2d(robotToCameraPose.toPose2d(), Pose2d.kZero));
        robotPose = new Pose2d(robotPose.getTranslation(), robotRotation);

        Logger.recordOutput("Vision/SingleTag/LatestRawPose", robotPose);

        singleTagPoses[tagIndex] =
                new SingleTagPoseEstimate(robotPose, observation.distanceMeters(), observation.timeStampSecs());
    }

    private static final LoggedTunableNumber timeToDiscardSingleTagObservation =
            new LoggedTunableNumber("Odometry/TimeToDiscardSingleTagObservation", 1.0);

    public Optional<Pose2d> getSingleTagPose(int tagID) {
        int tagIndex = tagID - 1;
        if (tagIndex < 0 || tagIndex >= singleTagPoses.length || singleTagPoses[tagIndex] == null) {
            return Optional.empty();
        }
        // Check if observation is old
        SingleTagPoseEstimate poseEstimate = singleTagPoses[tagIndex];
        if (Timer.getTimestamp() - poseEstimate.timestamp() >= timeToDiscardSingleTagObservation.get()) {
            return Optional.empty();
        }

        Optional<Pose2d> odometryPoseAtTime = odometryBuffer.getSample(poseEstimate.timestamp());
        if (odometryPoseAtTime.isEmpty()) return Optional.empty();

        // Move the estimate forward by how far the robot has driven since the picture was taken
        Pose2d pose = poseEstimate.pose().plus(new Transform2d(odometryPoseAtTime.get(), odometry.getPoseMeters()));
        Logger.recordOutput("AutoAlign/SingleTagPose", pose);
        return Optional.of(pose);
    }

    private Matrix<N3, N1> getStdDevs(VisionIO.PoseObservation poseObservation, double xyCoeff, double rotCoeff) {
        double xyStdDev = xyCoeff * Math.pow(poseObservation.avgTagDistance(), 2.0) / poseObservation.numTagsSeen();
        double rotStdDev = rotCoeff * Math.pow(poseObservation.avgTagDistance(), 2.0) / poseObservation.numTagsSeen();
        return VecBuilder.fill(
                xyStdDev,
                xyStdDev,
                DriverStation.isEnabled() && poseObservation.numTagsSeen() <= 1 ? Double.POSITIVE_INFINITY : rotStdDev);
    }

    private boolean shouldAcceptVision(VisionIO.PoseObservation poseObservation) {
        Pose3d estimatedPose = poseObservation.poseMeters();
        return poseObservation.numTagsSeen() >= MIN_ACCEPTED_NUM_TAGS // Must see sufficient tags
                && (poseObservation.numTagsSeen() > 1
                        || poseObservation.ambiguity() < MAX_AMBIGUITY) // Must be multiple tags or low ambiguity
                // Must be within field roughly
                && estimatedPose.getX() >= FieldConstants.fieldMinX - MAX_OUTSIDE_OF_FIELD_TOLERANCE
                && estimatedPose.getX() <= FieldConstants.fieldMaxX + MAX_OUTSIDE_OF_FIELD_TOLERANCE
                && estimatedPose.getY() >= FieldConstants.fieldMinY - MAX_OUTSIDE_OF_FIELD_TOLERANCE
                && estimatedPose.getY() <= FieldConstants.fieldMaxY + MAX_OUTSIDE_OF_FIELD_TOLERANCE
                // Must not be actively flying
                && Math.abs(estimatedPose.getZ()) <= MAX_ROBOT_Z_TOLERANCE;
    }

    public void setTrajectoryTarget(Pose2d target) {
        Logger.recordOutput("Odometry/Trajectory/TargetPose", target);
    }
}
