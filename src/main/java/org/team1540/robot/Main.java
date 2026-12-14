package org.team1540.robot;

import edu.wpi.first.wpilibj.RobotBase;

/** Program entry point. Do not add code here; start in {@link Robot} or {@link RobotContainer}. */
public final class Main {
    private Main() {}

    /** Starts the robot program. Called by the JVM on the roboRIO or in simulation. */
    public static void main(String... args) {
        RobotBase.startRobot(Robot::new);
    }
}
