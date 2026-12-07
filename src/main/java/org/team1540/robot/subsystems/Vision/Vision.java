package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.FieldConstants;
import org.team1540.robot.RobotState;
import org.team1540.robot.util.LoggedTracer;

import java.util.ArrayList;
import java.util.Arrays;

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
            disconnectedAlerts[i] = new Alert(ios[i].name+" disconnected", Alert.AlertType.kError);
        }

    }

    @Override
    public void periodic() {

        RobotState robotState = RobotState.getInstance();
        LoggedTracer.reset();
        lastSeenTagPoses.clear();
        lastRejectedPoses.clear();
        lastAcceptedPoses.clear();
        for (int i = 0; i < cameraIOs.length; i++) {

            VisionIOInputsAutoLogged input = cameraInputs[i];
            cameraIOs[i].updateInputs(cameraInputs[i]);
            Logger.processInputs("Vision/"+cameraIOs[i].name, cameraInputs[i]);
            for (VisionIO.PoseObservation obs : input.poseObs) {
                if (robotState.addVisionMeasurement(obs)) {
                    lastAcceptedPoses.add(obs.poseMeters());
                } else {
                    lastRejectedPoses.add(obs.poseMeters());
                }
            }

            for (VisionIO.SingleTagObservation obs : input.singleTagObs) {
                robotState.addSingleTagMeasurement(obs);
            }
            lastSeenTagPoses.addAll(Arrays.stream(input.seenTags)
                    .mapToObj(tagID ->
                            FieldConstants.aprilTagLayout.getTagPose(tagID).orElse(Pose3d.kZero))
                    .toList());
        }

        Logger.recordOutput("Vision/RejectedPoses", lastRejectedPoses.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/AcceptedPoses", lastAcceptedPoses.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/SeenTagPoses", lastSeenTagPoses.toArray(new Pose3d[0]));

        LoggedTracer.record("Vision");
    }

    public Vision createVisionReal() {
        return new Vision(new VisionIOPhoton[] {
            new VisionIOPhoton(VisionConstants.F_CAMERA_NAME, VisionConstants.F_CAMERA_TRANSFORM),
            new VisionIOPhoton(VisionConstants.B_CAMERA_NAME, VisionConstants.B_CAMERA_TRANSFORM)
        });
    }
    public Vision createVisionSim() {
        return new Vision(new VisionIOSim[] {
                new VisionIOSim(VisionConstants.F_CAMERA_NAME, VisionConstants.F_CAMERA_TRANSFORM),
                new VisionIOSim(VisionConstants.B_CAMERA_NAME, VisionConstants.B_CAMERA_TRANSFORM)
        });
    }
    public Vision createVisionDummy() {
        return new Vision(new VisionIO[]{
                new VisionIO(VisionConstants.F_CAMERA_NAME) {},
                new VisionIO(VisionConstants.B_CAMERA_NAME) {}
        });
    }
}
