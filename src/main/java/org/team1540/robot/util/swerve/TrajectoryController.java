package org.team1540.robot.util.swerve;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Follows a Choreo trajectory: uses the sample's velocity as feedforward and adds PID corrections
 * for x, y, and heading error.
 */
public class TrajectoryController {
    private final PIDController xController;
    private final PIDController yController;
    private final PIDController headingController;

    /** Translation gains are shared by x and y. Heading gains act on radians. */
    public TrajectoryController(
            double translationKP,
            double translationKI,
            double translationKD,
            double rotationKP,
            double rotationKI,
            double rotationKD) {
        xController = new PIDController(translationKP, translationKI, translationKD);
        yController = new PIDController(translationKP, translationKI, translationKD);
        headingController = new PIDController(rotationKP, rotationKI, rotationKD);
        headingController.enableContinuousInput(-Math.PI, Math.PI);
    }

    /**
     * @param currentPose where the robot is
     * @param trajectorySample where it should be
     * @return robot-relative speeds to drive at
     */
    public ChassisSpeeds calculate(Pose2d currentPose, SwerveSample trajectorySample) {
        var speeds = new ChassisSpeeds(
                trajectorySample.vx
                        + xController.calculate(currentPose.getTranslation().getX(), trajectorySample.x),
                trajectorySample.vy
                        + yController.calculate(currentPose.getTranslation().getY(), trajectorySample.y),
                trajectorySample.omega
                        + headingController.calculate(
                                currentPose.getRotation().getRadians(), trajectorySample.heading));
        return ChassisSpeeds.fromFieldRelativeSpeeds(speeds, currentPose.getRotation());
    }

    /** Replaces the x and y PID gains. */
    public void setTranslationPID(double kP, double kI, double kD) {
        xController.setPID(kP, kI, kD);
        yController.setPID(kP, kI, kD);
    }

    /** Replaces the heading PID gains. */
    public void setHeadingPID(double kP, double kI, double kD) {
        headingController.setPID(kP, kI, kD);
    }
}
