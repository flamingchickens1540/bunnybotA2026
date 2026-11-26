package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Vision extends SubsystemBase {
    VisionIO[] cameraIOs;
    VisionIOInputsAutoLogged[] cameraInputs;

    private static boolean hasInstance = false;

    private Vision(VisionIO[] ios) {
        if (hasInstance) throw new IllegalStateException("instance of arm already exists");
        hasInstance = true;
        this.cameraIOs = ios;
    }

    @Override
    public void periodic() {

    }

    public Vision createVisionReal() {
        return new Vision(new VisionIOPhoton[]{
                new VisionIOPhoton(VisionConstants.F_CAMERA_NAME, VisionConstants.F_CAMERA_TRANSFORM),
                new VisionIOPhoton(VisionConstants.B_CAMERA_NAME, VisionConstants.B_CAMERA_TRANSFORM)
        });
    }
}
