package org.team1540.robot.subsystems.Vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import java.io.IOException;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.team1540.robot.FieldConstants;

/**
 * Runs VisionIOPhoton against PhotonVision's own simulator. Tags are placed where our layout says. The simulated
 * coprocessor solves multi-tag with whichever layout we give it, like the layout uploaded to the real PhotonVision.
 */
class VisionIOPhotonSimTest {
    private static int cameraCount = 0;

    @BeforeAll
    static void initHal() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
    }

    @AfterAll
    static void resumeTiming() {
        SimHooks.resumeTiming();
    }

    private record Setup(VisionSystemSim sim, VisionIOPhoton io) {}

    private static Setup setup(AprilTagFieldLayout coprocessorLayout, Transform3d robotToCamera) {
        String name = "SimCam" + (cameraCount++);
        VisionSystemSim sim = new VisionSystemSim(name + "-world");
        sim.addAprilTags(FieldConstants.aprilTagLayout);
        SimCameraProperties props = new SimCameraProperties();
        props.setCalibration(1280, 800, Rotation2d.fromDegrees(100));
        props.setFPS(50);
        PhotonCameraSim cameraSim = new PhotonCameraSim(new PhotonCamera(name), props, coprocessorLayout);
        cameraSim.enableRawStream(false);
        cameraSim.enableProcessedStream(false);
        sim.addCamera(cameraSim, robotToCamera);
        return new Setup(sim, new VisionIOPhoton(name, robotToCamera));
    }

    private static VisionIOInputsAutoLogged step(Setup s, Pose2d robotPose) {
        VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();
        for (int i = 0; i < 3; i++) {
            SimHooks.stepTiming(0.05);
            s.sim().update(robotPose);
        }
        s.io().updateInputs(inputs);
        return inputs;
    }

    /** Finds a robot pose where this camera sees at least two tags at once (needed for multi-tag). */
    private static Pose2d findMultiTagPose(Setup s) {
        for (int tagId = 1; tagId <= 8; tagId++) {
            Pose2d tag = FieldConstants.aprilTagLayout
                    .getTagPose(tagId)
                    .orElseThrow()
                    .toPose2d();
            for (double back = 1.5; back <= 4.0; back += 0.5) {
                for (double side = -2.0; side <= 2.0; side += 0.5) {
                    Pose2d robot = tag.transformBy(new Transform2d(back, side, Rotation2d.k180deg));
                    VisionIOInputsAutoLogged in = step(s, robot);
                    for (VisionIO.PoseObservation obs : in.poseObs) {
                        if (obs.numTagsSeen() >= 2) return robot;
                    }
                }
            }
        }
        return null;
    }

    private static void assertMatches(Pose2d truth, VisionIO.PoseObservation obs, double tolMeters) {
        Pose2d est = obs.poseMeters().toPose2d();
        double err = est.getTranslation().getDistance(truth.getTranslation());
        double headingErr =
                Math.abs(est.getRotation().minus(truth.getRotation()).getDegrees());
        double tilt = Math.max(
                Math.abs(Units.radiansToDegrees(obs.poseMeters().getRotation().getX())),
                Math.abs(Units.radiansToDegrees(obs.poseMeters().getRotation().getY())));
        System.out.printf(
                "  tags=%d err=%.4f m heading err=%.3f deg tilt=%.3f deg z=%.4f%n",
                obs.numTagsSeen(), err, headingErr, tilt, obs.poseMeters().getZ());
        assertTrue(err < tolMeters, "position error " + err);
        assertTrue(headingErr < 1.0, "heading error " + headingErr);
        assertTrue(tilt < 1.0, "tilt " + tilt);
    }

    @Test
    void multiTagWorksWhenPhotonVisionHasOurLayout() {
        for (Transform3d cam : new Transform3d[] {
            VisionConstants.L_CAMERA_TRANSFORM, VisionConstants.R_CAMERA_TRANSFORM, VisionConstants.B_CAMERA_TRANSFORM
        }) {
            Setup s = setup(FieldConstants.aprilTagLayout, cam);
            Pose2d robot = findMultiTagPose(s);
            assertNotNull(robot, "no pose found where the camera sees two tags");
            VisionIOInputsAutoLogged in = step(s, robot);
            System.out.println("matching layout, robot at " + robot);
            assertTrue(in.connected);
            assertFalse(in.layoutMismatch);
            assertTrue(in.poseObs.length > 0);
            for (VisionIO.PoseObservation obs : in.poseObs) {
                assertTrue(obs.numTagsSeen() >= 2);
                assertMatches(robot, obs, 0.02);
            }
        }
    }

    @Test
    void mismatchedPhotonVisionLayoutIsDetectedAndSingleTagStillWorks() throws IOException {
        // The raw deploy file (origin at field center, not rotated): what likely got uploaded to PhotonVision
        AprilTagFieldLayout rawLayout =
                new AprilTagFieldLayout(Filesystem.getDeployDirectory().toPath().resolve("apriltags.json"));
        Setup reference = setup(FieldConstants.aprilTagLayout, VisionConstants.L_CAMERA_TRANSFORM);
        Pose2d robot = findMultiTagPose(reference);
        assertNotNull(robot);

        Setup s = setup(rawLayout, VisionConstants.L_CAMERA_TRANSFORM);
        VisionIOInputsAutoLogged in = step(s, robot);
        System.out.println("mismatched layout, robot at " + robot);
        assertTrue(in.layoutMismatch, "layout mismatch not detected");
        assertTrue(in.poseObs.length > 0, "no fallback pose");
        for (VisionIO.PoseObservation obs : in.poseObs) {
            assertEquals(1, obs.numTagsSeen(), "fallback must count as a single-tag estimate");
            assertMatches(robot, obs, 0.05);
        }
    }
}
