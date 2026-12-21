package org.team1540.robot.subsystems.Vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.Timer;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;
import org.team1540.robot.FieldConstants;
import org.team1540.robot.RobotState;
import org.team1540.robot.commands.AutoAlignCommands;

class SingleTagMathTest {
    @BeforeAll
    static void initHal() {
        assertTrue(HAL.initialize(500, 0));
    }

    private static final Transform3d[] CAMERAS = {
        VisionConstants.L_CAMERA_TRANSFORM, VisionConstants.R_CAMERA_TRANSFORM, VisionConstants.B_CAMERA_TRANSFORM
    };

    private static final List<TargetCorner> FOUR_CORNERS =
            List.of(new TargetCorner(0, 0), new TargetCorner(1, 0), new TargetCorner(1, 1), new TargetCorner(0, 1));

    private static SwerveModulePosition[] still() {
        return new SwerveModulePosition[] {
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition()
        };
    }

    /** Fakes what PhotonVision reports for a robot at a known pose, and checks RobotState recovers that pose. */
    @Test
    void singleTagPoseRecoversTruePose() {
        RobotState robotState = RobotState.getInstance();
        Random rng = new Random(1540);
        double timestamp = Timer.getTimestamp();
        double worstErrorMeters = 0.0;
        int checked = 0;

        for (int trial = 0; trial < 500; trial++) {
            int tagId = 1 + rng.nextInt(8);
            Pose3d tagPose = FieldConstants.aprilTagLayout.getTagPose(tagId).orElseThrow();
            Pose2d robotPose = tagPose.toPose2d()
                    .transformBy(new Transform2d(
                            0.4 + rng.nextDouble() * 2.6,
                            (rng.nextDouble() - 0.5) * 2.0,
                            Rotation2d.fromDegrees(180 + (rng.nextDouble() - 0.5) * 120)));
            Transform3d robotToCamera = CAMERAS[rng.nextInt(CAMERAS.length)];

            Pose3d fieldToCamera = new Pose3d(robotPose).plus(robotToCamera);
            Transform3d cameraToTag = new Transform3d(fieldToCamera, tagPose);
            if (cameraToTag.getX() < 0.1) continue; // tag is behind this camera

            PhotonTrackedTarget target = new PhotonTrackedTarget(
                    0, 0, 0, 0, tagId, -1, -1f, cameraToTag, cameraToTag, 0.05, FOUR_CORNERS, FOUR_CORNERS);

            timestamp += 0.02;
            // Robot sitting still with the gyro reading its true heading
            robotState.addOdometryObservation(still(), robotPose.getRotation(), timestamp);
            robotState.addSingleTagMeasurement(VisionIOPhoton.toSingleTagObservation(target, robotToCamera, timestamp));

            Optional<Pose2d> estimate = robotState.getSingleTagPose(tagId);
            assertTrue(estimate.isPresent(), "no single-tag estimate for tag " + tagId);
            double error = estimate.get().getTranslation().getDistance(robotPose.getTranslation());
            worstErrorMeters = Math.max(worstErrorMeters, error);
            assertEquals(
                    0.0,
                    estimate.get().getRotation().minus(robotPose.getRotation()).getRadians(),
                    1e-6);
            checked++;
        }

        System.out.printf("single-tag: %d poses checked, worst position error %.2e m%n", checked, worstErrorMeters);
        assertTrue(checked > 300);
        assertTrue(worstErrorMeters < 1e-6, "worst error " + worstErrorMeters);
    }

    /** The "is this vision pose on the field" check must accept a robot sitting at any scoring pose. */
    @Test
    void scoringPosesAreInsideFieldBounds() {
        for (AutoAlignCommands.ScoringTagLocation tag : AutoAlignCommands.scoringTagLocations) {
            Pose2d p = tag.scoringPose;
            assertNotNull(p, "tag " + tag.tagID + " has no scoring pose");
            boolean inside = p.getX() >= FieldConstants.fieldMinX
                    && p.getX() <= FieldConstants.fieldMaxX
                    && p.getY() >= FieldConstants.fieldMinY
                    && p.getY() <= FieldConstants.fieldMaxY;
            boolean insideOldBounds = p.getX() >= -0.1 && p.getX() <= 16.822 && p.getY() >= -0.1 && p.getY() <= 8.126;
            System.out.printf(
                    "tag %d scoring pose (%.2f, %.2f): new bounds %s, old bounds %s%n",
                    tag.tagID, p.getX(), p.getY(), inside ? "ok" : "REJECTED", insideOldBounds ? "ok" : "REJECTED");
            assertTrue(inside, "tag " + tag.tagID + " scoring pose outside field bounds");
        }
    }
}
