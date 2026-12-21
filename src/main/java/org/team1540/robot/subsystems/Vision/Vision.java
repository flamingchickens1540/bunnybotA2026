package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.Arrays;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.FieldConstants;
import org.team1540.robot.RobotState;
import org.team1540.robot.util.LoggedTracer;

public class Vision extends SubsystemBase {
    /**
     * The robot drives flat, so a vision pose tilted more than this means the camera's mount angle in
     * VisionConstants doesn't match how it is really mounted.
     */
    private static final double MAX_EXPECTED_TILT_DEG = 15.0;

    VisionIO[] cameraIOs;
    VisionIOInputsAutoLogged[] cameraInputs;
    Alert[] disconnectedAlerts;
    Alert[] layoutMismatchAlerts;
    Alert[] tiltAlerts;
    Debouncer[] tiltDebouncers;

    ArrayList<Pose3d> lastRejectedPoses = new ArrayList<>();
    ArrayList<Pose3d> lastAcceptedPoses = new ArrayList<>();
    ArrayList<Pose3d> lastSeenTagPoses = new ArrayList<>();

    private static boolean hasInstance = false;

    private Vision(VisionIO[] ios) {
        if (hasInstance) throw new IllegalStateException("instance of vision already exists");
        hasInstance = true;
        this.cameraIOs = ios;
        cameraInputs = new VisionIOInputsAutoLogged[ios.length];
        disconnectedAlerts = new Alert[ios.length];
        layoutMismatchAlerts = new Alert[ios.length];
        tiltAlerts = new Alert[ios.length];
        tiltDebouncers = new Debouncer[ios.length];
        for (int i = 0; i < ios.length; i++) {
            cameraInputs[i] = new VisionIOInputsAutoLogged();
            disconnectedAlerts[i] = new Alert(ios[i].name + " disconnected", Alert.AlertType.kError);
            layoutMismatchAlerts[i] = new Alert(
                    ios[i].name
                            + ": PhotonVision's AprilTag layout doesn't match the robot code's, multi-tag poses are"
                            + " being ignored. Upload photonvision-apriltags.json from the repo to PhotonVision.",
                    Alert.AlertType.kWarning);
            tiltAlerts[i] = new Alert(
                    ios[i].name
                            + ": vision says the robot is tilted. The camera's mount angle in VisionConstants is"
                            + " probably wrong (check the pitch sign).",
                    Alert.AlertType.kWarning);
            tiltDebouncers[i] = new Debouncer(1.0, Debouncer.DebounceType.kBoth);
        }
    }

    @Override
    public void periodic() {

        RobotState robotState = RobotState.getInstance();
        LoggedTracer.reset();

        lastSeenTagPoses.clear();
        lastRejectedPoses.clear();
        lastAcceptedPoses.clear();

        // Cycling through Cameras
        for (int i = 0; i < cameraIOs.length; i++) {

            // Updating inputs of camera
            VisionIOInputsAutoLogged input = cameraInputs[i];
            cameraIOs[i].updateInputs(cameraInputs[i]);

            Logger.processInputs("Vision/" + cameraIOs[i].name, cameraInputs[i]);

            disconnectedAlerts[i].set(!input.connected);
            layoutMismatchAlerts[i].set(input.layoutMismatch);

            // Sending pose observations to robot state and adding them to rejected or accepted pose lists based on if
            // they are good
            for (VisionIO.PoseObservation obs : input.poseObs) {
                if (robotState.addVisionMeasurement(obs)) {
                    lastAcceptedPoses.add(obs.poseMeters());
                } else {
                    lastRejectedPoses.add(obs.poseMeters());
                }
                checkTilt(i, obs);
            }

            // Sending single tag observations to robot state
            for (VisionIO.SingleTagObservation obs : input.singleTagObs) {
                robotState.addSingleTagMeasurement(obs);
            }

            // Adding single tag observations to last tags seen list
            if (input.seenTags.length > 0) {
                lastSeenTagPoses.addAll(Arrays.stream(input.seenTags)
                        .mapToObj(tagID ->
                                FieldConstants.aprilTagLayout.getTagPose(tagID).orElse(Pose3d.kZero))
                        .toList());
            }
        }

        // Logging yayyy

        Logger.recordOutput("Vision/RejectedPoses", lastRejectedPoses.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/AcceptedPoses", lastAcceptedPoses.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/SeenTagPoses", lastSeenTagPoses.toArray(new Pose3d[0]));

        LoggedTracer.record("Vision");
    }

    /** Logs how tilted this camera thinks the robot is, and warns if it's clearly wrong. */
    private void checkTilt(int cameraIndex, VisionIO.PoseObservation obs) {
        // Ambiguous single-tag poses can be tilted for reasons that have nothing to do with the mount
        if (obs.numTagsSeen() < 2 && obs.ambiguity() >= VisionConstants.MAX_AMBIGUITY) return;

        double pitchDeg = Units.radiansToDegrees(obs.poseMeters().getRotation().getY());
        double rollDeg = Units.radiansToDegrees(obs.poseMeters().getRotation().getX());
        String prefix = "Vision/" + cameraIOs[cameraIndex].name + "/";
        Logger.recordOutput(prefix + "RobotPitchDeg", pitchDeg);
        Logger.recordOutput(prefix + "RobotRollDeg", rollDeg);

        boolean tilted = Math.abs(pitchDeg) > MAX_EXPECTED_TILT_DEG || Math.abs(rollDeg) > MAX_EXPECTED_TILT_DEG;
        tiltAlerts[cameraIndex].set(tiltDebouncers[cameraIndex].calculate(tilted));
    }

    public static Vision createVisionReal() {
        return new Vision(new VisionIOPhoton[] {
            new VisionIOPhoton(VisionConstants.L_CAMERA_NAME, VisionConstants.L_CAMERA_TRANSFORM),
            new VisionIOPhoton(VisionConstants.R_CAMERA_NAME, VisionConstants.R_CAMERA_TRANSFORM),
            new VisionIOPhoton(VisionConstants.B_CAMERA_NAME, VisionConstants.B_CAMERA_TRANSFORM)
        });
    }

    public static Vision createVisionSim() {
        return new Vision(new VisionIOSim[] {
            new VisionIOSim(VisionConstants.L_CAMERA_NAME, VisionConstants.L_CAMERA_TRANSFORM),
            new VisionIOSim(VisionConstants.R_CAMERA_NAME, VisionConstants.R_CAMERA_TRANSFORM),
            new VisionIOSim(VisionConstants.B_CAMERA_NAME, VisionConstants.B_CAMERA_TRANSFORM)
        });
    }

    public static Vision createVisionDummy() {
        return new Vision(new VisionIO[] {
            new VisionIO(VisionConstants.L_CAMERA_NAME) {},
            new VisionIO(VisionConstants.R_CAMERA_NAME) {},
            new VisionIO(VisionConstants.B_CAMERA_NAME) {}
        });
    }
}
