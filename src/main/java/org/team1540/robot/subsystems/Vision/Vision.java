package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.Arrays;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.FieldConstants;
import org.team1540.robot.RobotState;
import org.team1540.robot.util.LoggedTracer;

public class Vision extends SubsystemBase {
    VisionIO[] cameraIOs;
    VisionIOInputsAutoLogged[] cameraInputs;
    Alert[] disconnectedAlerts;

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
        for (int i = 0; i < ios.length; i++) {
            cameraInputs[i] = new VisionIOInputsAutoLogged();
            disconnectedAlerts[i] = new Alert(ios[i].name + " disconnected", Alert.AlertType.kError);
        }
    }

    @Override
    public void periodic() {
        System.out.println("called vision periodic");
        System.out.println("cameraIOs is null: " + (cameraIOs == null));
        System.out.println("Camera count: " + cameraIOs.length);

        RobotState robotState = RobotState.getInstance();
        LoggedTracer.reset();

        lastSeenTagPoses.clear();
        lastRejectedPoses.clear();
        lastAcceptedPoses.clear();

        // Cycling through Cameras
        for (int i = 0; i < cameraIOs.length; i++) {
            System.out.println("called a motor");

            // Updating inputs of camera
            VisionIOInputsAutoLogged input = cameraInputs[i];
            cameraIOs[i].updateInputs(cameraInputs[i]);

            Logger.processInputs("Vision/" + cameraIOs[i].name, cameraInputs[i]);

            // Sending pose observations to robot state and adding them to rejected or accepted pose lists based on if
            // they are good
            System.out.println("obs: " + Arrays.toString(input.poseObs));
            for (VisionIO.PoseObservation obs : input.poseObs) {
                if (robotState.addVisionMeasurement(obs)) {
                    lastAcceptedPoses.add(obs.poseMeters());
                } else {
                    lastRejectedPoses.add(obs.poseMeters());
                }
            }

            //             Sending single tag observations to robot state
            for (VisionIO.SingleTagObservation obs : input.singleTagObs) {
                robotState.addSingleTagMeasurement(obs);
            }
            // temporarily removed due to a lack of compatability with robot state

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

    public Vision createVisionDummy() {
        return new Vision(new VisionIO[] {
            new VisionIO(VisionConstants.L_CAMERA_NAME) {},
            new VisionIO(VisionConstants.R_CAMERA_NAME) {},
            new VisionIO(VisionConstants.B_CAMERA_NAME) {}
        });
    }
}
