package org.team1540.robot;

import org.team1540.robot.subsystems.Vision.VisionIO;

public class RobotState {
    public static RobotState getInstance() {
        return new RobotState();
    }

    public boolean addVisionMeasurement(VisionIO.PoseObservation visionPose) {
        return true;
    }

    public void addSingleTagMeasurement(VisionIO.SingleTagObservation observation) {}
}
